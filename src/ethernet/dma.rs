//! STM32F4 Ethernet DMA descriptor rings and packet-buffer ownership.
//!
//! This module is the only owner of the DMA-visible storage and its raw-pointer
//! access. Safe entry points preserve the descriptor ownership and barrier order.

use core::ptr::{addr_of_mut, read_volatile, write_volatile};
use stm32f4xx_hal::pac;

pub(super) const RX_COUNT: usize = 2;
const FRAME_CAPACITY: usize = 1536;
const DESC_OWN: u32 = 1 << 31;
const RX_DESC_FS: u32 = 1 << 9;
const RX_DESC_LS: u32 = 1 << 8;
const RX_DESC_ES: u32 = 1 << 15;
const RX_DESC_FL_SHIFT: u32 = 16;
const RX_DESC_RCH: u32 = 1 << 14;
const TX_DESC_TCH: u32 = 1 << 20;
const TX_DESC_FS: u32 = 1 << 28;
const TX_DESC_LS: u32 = 1 << 29;
const TX_DESC_IC: u32 = 1 << 30;

/// Basic four-word descriptor; enhanced descriptors are disabled.
#[repr(C, align(8))]
struct DmaDescriptor {
    words: [u32; 4],
}

#[repr(C, align(4))]
struct FrameBuffer([u8; FRAME_CAPACITY]);

// DMA descriptors and packet buffers occupy DMA-accessible DEMO_CANVAS.
// HTTP/TCP byte buffers follow them in main SRAM; socket metadata lives in CCM.
#[repr(C, align(8))]
struct EthernetDmaStorage {
    rx_descriptors: [DmaDescriptor; RX_COUNT],
    rx_buffers: [FrameBuffer; RX_COUNT],
    tx_descriptor: DmaDescriptor,
    tx_buffer: FrameBuffer,
}

const _: () = assert!(
    core::mem::size_of::<EthernetDmaStorage>()
        <= crate::memory::CDC_ETHERNET_DMA_STORAGE_BYTES
);

#[inline]
fn storage_ptr() -> *mut EthernetDmaStorage {
    crate::memory::ethernet_dma_storage_ptr().cast()
}

/// Initialize the chained RX ring and single chained TX descriptor.
/// Returns the RX and TX descriptor-list base addresses for DMARDLAR/DMATDLAR.
pub(super) fn initialize_descriptors() -> (u32, u32) {
    unsafe {
        let storage = storage_ptr();
        let rx_desc = addr_of_mut!((*storage).rx_descriptors).cast::<DmaDescriptor>();
        let rx_buf = addr_of_mut!((*storage).rx_buffers).cast::<FrameBuffer>();
        for i in 0..RX_COUNT {
            let desc = rx_desc.add(i);
            let next = rx_desc.add((i + 1) % RX_COUNT);
            let buffer = rx_buf.add(i);
            write_volatile(addr_of_mut!((*desc).words[1]), RX_DESC_RCH | FRAME_CAPACITY as u32);
            write_volatile(addr_of_mut!((*desc).words[2]), (*buffer).0.as_mut_ptr() as u32);
            write_volatile(addr_of_mut!((*desc).words[3]), next as u32);
            core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::Release);
            write_volatile(addr_of_mut!((*desc).words[0]), DESC_OWN);
        }

        let tx_desc = addr_of_mut!((*storage).tx_descriptor);
        let tx_buf = addr_of_mut!((*storage).tx_buffer);
        // TCH is TDES0 bit 20; TDES1 holds only the buffer byte count.
        write_volatile(addr_of_mut!((*tx_desc).words[0]), TX_DESC_TCH);
        write_volatile(addr_of_mut!((*tx_desc).words[1]), 0);
        write_volatile(addr_of_mut!((*tx_desc).words[2]), (*tx_buf).0.as_mut_ptr() as u32);
        write_volatile(addr_of_mut!((*tx_desc).words[3]), tx_desc as u32);

        (rx_desc as u32, tx_desc as u32)
    }
}

/// Return the current RX frame length, or None if the DMA still owns the
/// descriptor. Invalid/error frames are re-armed and reported as no frame.
pub(super) fn rx_ready(index: usize) -> Option<Option<usize>> {
    unsafe {
        let desc = addr_of_mut!((*storage_ptr()).rx_descriptors)
            .cast::<DmaDescriptor>()
            .add(index);
        let status = read_volatile(addr_of_mut!((*desc).words[0]));
        if status & DESC_OWN != 0 {
            return None;
        }
        let length = ((status >> RX_DESC_FL_SHIFT) & 0x3fff) as usize;
        if status & RX_DESC_ES != 0
            || status & (RX_DESC_FS | RX_DESC_LS) != (RX_DESC_FS | RX_DESC_LS)
            || length < 14
            || length > FRAME_CAPACITY
        {
            rearm_rx_descriptor(desc);
            write_volatile((*pac::ETHERNET_DMA::PTR).dmarpdr().as_ptr(), 0);
            return Some(None);
        }
        Some(Some(length))
    }
}

#[inline]
fn rearm_rx_descriptor(desc: *mut DmaDescriptor) {
    unsafe {
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::Release);
        write_volatile(addr_of_mut!((*desc).words[0]), DESC_OWN);
    }
}

/// Give a consumed RX buffer back to DMA after the caller has finished reading it.
pub(super) fn consume_rx<R, F>(index: usize, length: usize, f: F) -> R
where
    F: FnOnce(&[u8]) -> R,
{
    unsafe {
        let buffer = addr_of_mut!((*storage_ptr()).rx_buffers)
            .cast::<FrameBuffer>()
            .add(index);
        let bytes = core::slice::from_raw_parts((*buffer).0.as_ptr(), length);
        let result = f(bytes);
        let desc = addr_of_mut!((*storage_ptr()).rx_descriptors)
            .cast::<DmaDescriptor>()
            .add(index);
        rearm_rx_descriptor(desc);
        cortex_m::asm::dsb();
        write_volatile((*pac::ETHERNET_DMA::PTR).dmarpdr().as_ptr(), 0);
        result
    }
}

/// Whether the single TX descriptor is available to the CPU.
pub(super) fn tx_ready() -> bool {
    unsafe {
        read_volatile(addr_of_mut!((*storage_ptr()).tx_descriptor.words[0])) & DESC_OWN == 0
    }
}

/// Fill and submit the single TX buffer. Ownership transfers only after the
/// buffer and TDES1 length are written and the hardware barrier has completed.
pub(super) fn consume_tx<R, F>(length: usize, f: F) -> R
where
    F: FnOnce(&mut [u8]) -> R,
{
    assert!(length <= FRAME_CAPACITY);
    unsafe {
        let buffer = addr_of_mut!((*storage_ptr()).tx_buffer);
        let bytes = core::slice::from_raw_parts_mut((*buffer).0.as_mut_ptr(), length);
        let result = f(bytes);
        write_volatile(addr_of_mut!((*storage_ptr()).tx_descriptor.words[1]), length as u32);
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::Release);
        cortex_m::asm::dsb();
        write_volatile(
            addr_of_mut!((*storage_ptr()).tx_descriptor.words[0]),
            DESC_OWN | TX_DESC_TCH | TX_DESC_FS | TX_DESC_LS | TX_DESC_IC,
        );
        // Issue transmit poll demand only after transferring descriptor ownership.
        write_volatile(
            (*pac::ETHERNET_DMA::PTR).dmatpdr().as_ptr(),
            addr_of_mut!((*storage_ptr()).tx_descriptor) as u32,
        );
        result
    }
}
