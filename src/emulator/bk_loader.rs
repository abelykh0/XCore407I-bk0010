//! BK-0010 short-format BIN loading.
//!
//! The loader owns image setup and execution handoff. Actual memory writes
//! still go through the existing C platform memory bus so I/O side effects,
//! video mapping, and extended-RAM behavior remain unchanged.

const MEMORY_END: u32 = 0o100000;
const HEADER_LOAD_ADDRESS: u32 = 0o264;
const HEADER_DATA_LENGTH: u32 = 0o266;
const SCREEN_DUMP_ADDRESS: u16 = 0o40000;
const SCREEN_DUMP_LENGTH: u16 = 0o40000;

const SP: usize = 6;
const PC: usize = 7;
const CC_N: u8 = 0o10;
const CC_Z: u8 = 0o04;
const CC_C: u8 = 0o01;

#[repr(C)]
struct PdpRegs {
    regs: [u16; 8],
    psw: u8,
    ir: u16,
    ea_addr: u16,
    total: u32,
    look_time: u32,
}

// pdp_regs is 32 bytes on the 32-bit ARM C ABI used by this firmware.
const _: [(); 32] = [(); core::mem::size_of::<PdpRegs>()];

unsafe extern "C" {
    static mut pdp: PdpRegs;
    static mut port0177664: u16;
    // These two C memory-bus entry points currently ignore the pdp pointer;
    // sl_word only forwards it to sl_byte. Keep the pointer valid regardless.
    safe fn sl_word(p: *mut PdpRegs, addr: u32, value: u16) -> i32;
    safe fn sl_byte(p: *mut PdpRegs, addr: u32, value: u8) -> i32;
    safe fn bk_video_shift_changed(shift: u16);
}

#[inline(always)]
fn pdp_ptr() -> *mut PdpRegs {
    // SAFETY: pdp is the single C CPU-state object; the C memory-bus routines
    // expect its address and do not retain the pointer.
    core::ptr::addr_of_mut!(pdp)
}

#[inline(always)]
fn write_word(addr: u32, value: u16) -> Result<(), ()> {
    if sl_word(pdp_ptr(), addr, value) == 0 {
        Ok(())
    } else {
        Err(())
    }
}

/// Prepare the BK monitor's four-byte short-image header before payload data.
///
/// The monitor receives the header into system cells 264/266 first. Payload
/// bytes are then written, so an image overlapping those cells overwrites it.
pub fn prepare(load_addr: u16, data_len: u16) -> Result<(), ()> {
    if u32::from(load_addr) + u32::from(data_len) > MEMORY_END {
        return Err(());
    }

    // F3 full-memory images span base RAM and the reclaimed 12 KiB extended
    // program-RAM window. Select that map before streaming the payload.
    if load_addr == 0x0200 && data_len == 0x6E00 {
        // SAFETY: port0177664 is the C platform's single-owner BK scroll/map
        // register. The emulator loader runs in foreground context.
        let shift = unsafe {
            let register = core::ptr::addr_of_mut!(port0177664);
            let value = register.read() & !0x0200;
            register.write(value);
            value
        };
        bk_video_shift_changed(shift);
    }

    write_word(HEADER_LOAD_ADDRESS, load_addr)?;
    write_word(HEADER_DATA_LENGTH, data_len)
}

/// Write one bounded chunk through the existing C memory bus.
pub fn write(load_addr: u16, offset: u32, data: &[u8]) -> Result<(), ()> {
    let start = u32::from(load_addr);
    if start >= MEMORY_END
        || offset > MEMORY_END - start
        || data.len() as u32 > MEMORY_END - start - offset
    {
        return Err(());
    }

    let cpu = pdp_ptr();
    for (index, &byte) in data.iter().enumerate() {
        let address = start + offset + index as u32;
        if sl_byte(cpu, address, byte) != 0 {
            return Err(());
        }
    }
    Ok(())
}

/// Finish loading and reproduce the BK monitor's CALL (R5) startup state.
///
/// Returns Ok(false) for a full-screen memory dump, which updates video RAM
/// but leaves the monitor running; Ok(true) means the program was started.
pub fn finish(load_addr: u16, data_len: u16) -> Result<bool, ()> {
    if u32::from(load_addr) + u32::from(data_len) > MEMORY_END {
        return Err(());
    }

    if load_addr == SCREEN_DUMP_ADDRESS && data_len == SCREEN_DUMP_LENGTH {
        return Ok(false);
    }

    // SAFETY: pdp is the live C CPU-state object. The C CPU engine is paused
    // while the file browser performs the load in foreground context.
    unsafe {
        let cpu = core::ptr::addr_of_mut!(pdp);
        (*cpu).regs[SP] = 0o1000;
        (*cpu).regs[SP] -= 2;
        if sl_word(cpu, u32::from((*cpu).regs[SP]), 0o100400) != 0 {
            return Err(());
        }
        (*cpu).regs[PC] = load_addr;

        // MOV 264,R5 sets N/Z and clears V; CALL preserves C.
        (*cpu).psw &= CC_C;
        if load_addr & 0o100000 != 0 {
            (*cpu).psw |= CC_N;
        }
        if load_addr == 0 {
            (*cpu).psw |= CC_Z;
        }
    }

    Ok(true)
}
