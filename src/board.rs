use cortex_m::peripheral::{DWT, NVIC, SCB};
use core::sync::atomic::{AtomicU32, Ordering};
use stm32f4::stm32f407::interrupt;
use stm32f4xx_hal::gpio::{GpioExt, PinState, Pull, Speed};
use stm32f4xx_hal::pac;

const RTC_WKUP_PRIORITY: u8 = 14;
const CYCLES_PER_MILLISECOND: u32 = SYSTEM_CORE_CLOCK_HZ / 1_000;

static MILLIS_BASE: AtomicU32 = AtomicU32::new(0);
static MILLIS_LAST_CYCLE: AtomicU32 = AtomicU32::new(0);
static MILLIS_REMAINDER_CYCLES: AtomicU32 = AtomicU32::new(0);

/// Read a continuous 32-bit millisecond clock derived from DWT CYCCNT.
/// RTC_WKUP extends the 32-bit DWT counter once per second.
#[inline]
pub(crate) fn millis() -> u32 {
    cortex_m::interrupt::free(|_| {
        let now = DWT::cycle_count();
        let last = MILLIS_LAST_CYCLE.load(Ordering::Relaxed);
        let remainder = MILLIS_REMAINDER_CYCLES.load(Ordering::Relaxed);
        let delta = now.wrapping_sub(last);
        let whole_ms = delta / CYCLES_PER_MILLISECOND;
        let partial_cycles = delta % CYCLES_PER_MILLISECOND + remainder;
        let additional_ms = partial_cycles / CYCLES_PER_MILLISECOND;
        MILLIS_BASE
            .load(Ordering::Relaxed)
            .wrapping_add(whole_ms)
            .wrapping_add(additional_ms)
    })
}

/// Configure RTC_WKUP at 1 Hz as the DWT counter-extension interrupt.
/// The existing RTC calendar and LSE prescalers are not changed.
pub(crate) fn initialize_millis_timebase(rtc: &pac::RTC, nvic: &mut NVIC) -> bool {
    cortex_m::interrupt::free(|_| {
        MILLIS_BASE.store(0, Ordering::Relaxed);
        MILLIS_REMAINDER_CYCLES.store(0, Ordering::Relaxed);
        MILLIS_LAST_CYCLE.store(DWT::cycle_count(), Ordering::Relaxed);
    });

    rtc.wpr().write(|w| unsafe { w.bits(0xca) });
    rtc.wpr().write(|w| unsafe { w.bits(0x53) });
    rtc.cr().modify(|_, w| w.wute().clear_bit().wutie().clear_bit());

    let mut timeout = 1_000_000u32;
    while !rtc.isr().read().wutwf().bit_is_set() && timeout != 0 {
        timeout -= 1;
    }
    if !rtc.isr().read().wutwf().bit_is_set() {
        rtc.wpr().write(|w| unsafe { w.bits(0xff) });
        return false;
    }

    // CK_SPRE is 1 Hz with the existing LSE prescalers; WUTR=0 is one second.
    rtc.wutr().write(|w| unsafe { w.bits(0) });
    rtc.isr().modify(|_, w| w.wutf().clear());
    rtc.cr().modify(|_, w| unsafe {
        w.wucksel().bits(0b100).wutie().set_bit()
    });

    // RTC wakeup is connected to EXTI line 22 (rising edge).
    let exti = unsafe { &*pac::EXTI::ptr() };
    exti.imr().modify(|_, w| w.mr22().set_bit());
    exti.rtsr().modify(|_, w| w.tr22().set_bit());
    exti.pr().write(|w| w.pr22().set_bit());

    unsafe {
        nvic.set_priority(interrupt::RTC_WKUP, RTC_WKUP_PRIORITY << 4);
        NVIC::unpend(interrupt::RTC_WKUP);
    }

    rtc.cr().modify(|_, w| w.wute().set_bit());
    rtc.wpr().write(|w| unsafe { w.bits(0xff) });
    unsafe { NVIC::unmask(interrupt::RTC_WKUP) };
    true
}

/// Extend DWT CYCCNT from the 1 Hz RTC wakeup interrupt.
pub(crate) fn on_rtc_wakeup_interrupt() {
    let rtc = unsafe { &*pac::RTC::ptr() };
    let exti = unsafe { &*pac::EXTI::ptr() };

    // Keep the sample and accumulated state update atomic with respect to
    // higher-priority IRQs that may call millis() through TinyUSB callbacks.
    cortex_m::interrupt::free(|_| {
        let now = DWT::cycle_count();

        rtc.wpr().write(|w| unsafe { w.bits(0xca) });
        rtc.wpr().write(|w| unsafe { w.bits(0x53) });
        rtc.isr().modify(|_, w| w.wutf().clear());
        rtc.wpr().write(|w| unsafe { w.bits(0xff) });
        exti.pr().write(|w| w.pr22().set_bit());

        let last = MILLIS_LAST_CYCLE.load(Ordering::Relaxed);
        let remainder = MILLIS_REMAINDER_CYCLES.load(Ordering::Relaxed);
        let delta = now.wrapping_sub(last);
        let whole_ms = delta / CYCLES_PER_MILLISECOND;
        let partial_cycles = delta % CYCLES_PER_MILLISECOND + remainder;
        let additional_ms = partial_cycles / CYCLES_PER_MILLISECOND;
        MILLIS_BASE.fetch_add(
            whole_ms.wrapping_add(additional_ms),
            Ordering::Relaxed,
        );
        MILLIS_REMAINDER_CYCLES.store(
            partial_cycles % CYCLES_PER_MILLISECOND,
            Ordering::Relaxed,
        );
        MILLIS_LAST_CYCLE.store(now, Ordering::Relaxed);
    });
}

/// TinyUSB's no-RTOS time source. Preserve the C ABI while using DWT time.
#[unsafe(no_mangle)]
pub extern "C" fn tusb_time_millis_api() -> u32 {
    millis()
}

use xcore407i_blinker::SYSTEM_CORE_CLOCK_HZ;

#[unsafe(no_mangle)]
pub static SystemCoreClock: u32 = SYSTEM_CORE_CLOCK_HZ;

// C BK platform callback: return the low 32 bits of Unix milliseconds (UTC).
#[unsafe(no_mangle)]
pub extern "C" fn bk_rtc_unix_millis() -> u32 {
    let rtc = unsafe { &*pac::RTC::ptr() };
    xcore407i_blinker::rtc::unix_time_millis(rtc)
}

/// Set the NVIC preemption-priority grouping.
/// STM32F407 implements four priority bits, stored in the upper nibble.
pub(crate) fn configure_exception_priorities(scb: &mut SCB) {
    const SCB_AIRCR: *mut u32 = 0xE000_ED0C as *mut u32;

    unsafe {
        // PRIGROUP=0: all implemented priority bits are preemption priority.
        let aircr = core::ptr::read_volatile(SCB_AIRCR);
        core::ptr::write_volatile(SCB_AIRCR, (aircr & !(7 << 8)) | (0x5FA << 16));

        // SysTick is unused. RTC_WKUP is configured separately before it
        // is unmasked; OTG_HS is enabled after TinyUSB device initialization.
        NVIC::mask(interrupt::OTG_HS);
        NVIC::unpend(interrupt::OTG_HS);
    }
}

pub(crate) fn enable_cycle_counter(core: &mut cortex_m::Peripherals) {
    // DWT access is provided by cortex-m; global trace must be enabled first.
    core.DCB.enable_trace();
    core.DWT.set_cycle_count(0);
    core.DWT.enable_cycle_counter();
}
 
pub(crate) fn system_clock_168mhz(rcc: &pac::RCC, pwr: &pac::PWR, flash: &pac::FLASH) {
    // The board has the 8 MHz HSE crystal used by the original firmware.
    rcc.apb1enr().modify(|_, w| w.pwren().set_bit());
    pwr.cr().modify(|_, w| w.vos().set_bit()); // scale 1

    // Enable instruction/data caches, prefetch, and five wait states.
    flash.acr().write(|w| {
        w.latency().ws5()
            .prften().enabled()
            .icen().enabled()
            .dcen().enabled()
    });

    rcc.cr().modify(|_, w| w.hseon().set_bit());
    while !rcc.cr().read().hserdy().bit_is_set() {}

    // PLLM=4, PLLN=168, PLLP=/2, PLL source=HSE, PLLQ=7.
    rcc.pllcfgr().write(|w| unsafe {
        w.pllm().bits(4)
            .plln().bits(168)
            .pllp().div2()
            .pllsrc().hse()
            .pllq().bits(7)
    });

    rcc.cr().modify(|_, w| w.pllon().set_bit());
    while !rcc.cr().read().pllrdy().bit_is_set() {}

    // HCLK=/1, APB1=/4, APB2=/2, then switch SYSCLK to PLL.
    rcc.cfgr().modify(|_, w| {
        w.hpre().div1()
            .ppre1().div4()
            .ppre2().div2()
            .sw().pll()
    });

    while rcc.cfgr().read().sws().bits() != 2 {}
}

/// Configure the STM32F407 RMII pin muxes for the XCore407I.
///
/// The board has a dedicated, always-powered 50 MHz oscillator for the
/// DP83848. Its output is routed to both the PHY X1/REF_CLK input and MCU PA1.
/// There is no MCU PLL or GPIO output configuration needed to generate this
/// clock: PA1 must receive it as ETH_RMII_REF_CLK (AF11).
///
/// The XCore407I routes TX_EN/TXD0/TXD1 to PG11/PG13/PG14, avoiding the
/// USB3300 ULPI pins PB11/PB12/PB13. PC1 is shared with USB FS VBUS enable,
/// so this function is called only after CDC boot selection has shut down
/// the FS host. USB HS ULPI pins are not touched.
pub(crate) fn configure_ethernet_pins() {
    unsafe {
        // Make this routine self-contained: enable GPIOA for the external
        // RMII reference-clock input, GPIOC for RX/MDC, and GPIOG for TX.
        let rcc = &*pac::RCC::ptr();
        rcc.ahb1enr().modify(|_, w| {
            w.gpioaen().set_bit()
                .gpiocen().set_bit()
                .gpiogen().set_bit()
        });
        let _ = rcc.ahb1enr().read();

        let gpioa = &*pac::GPIOA::ptr();
        let gpioc = &*pac::GPIOC::ptr();
        let gpiog = &*pac::GPIOG::ptr();

        macro_rules! configure_rmii_pin {
            ($gpio:expr, $pin:expr) => {{
                let pin = $pin as u32;
                let mode_shift = pin * 2;
                let mode_mask = 0b11 << mode_shift;
                let af_shift = (pin & 7) * 4;

                $gpio.moder().modify(|r, w| {
                    w.bits((r.bits() & !mode_mask) | (0b10 << mode_shift))
                });
                $gpio.otyper().modify(|r, w| {
                    w.bits(r.bits() & !(1 << pin))
                });
                $gpio.ospeedr().modify(|r, w| {
                    w.bits((r.bits() & !mode_mask) | (0b11 << mode_shift))
                });
                $gpio.pupdr().modify(|r, w| {
                    w.bits(r.bits() & !mode_mask)
                });

                if pin < 8 {
                    $gpio.afrl().modify(|r, w| {
                        w.bits((r.bits() & !(0xF << af_shift)) | (0xB << af_shift))
                    });
                } else {
                    $gpio.afrh().modify(|r, w| {
                        w.bits((r.bits() & !(0xF << af_shift)) | (0xB << af_shift))
                    });
                }
            }};
        }

        configure_rmii_pin!(gpioa, 1);  // RMII_REF_CLK
        configure_rmii_pin!(gpioa, 2);  // RMII_MDIO
        configure_rmii_pin!(gpioa, 7);  // RMII_CRS_DV
        configure_rmii_pin!(gpioc, 1);  // RMII_MDC (was USB FS VBUS enable)
        configure_rmii_pin!(gpioc, 4);  // RMII_RXD0
        configure_rmii_pin!(gpioc, 5);  // RMII_RXD1
        configure_rmii_pin!(gpiog, 11); // RMII_TX_EN (alternate board routing)
        configure_rmii_pin!(gpiog, 13); // RMII_TXD0 (alternate board routing)
        configure_rmii_pin!(gpiog, 14); // RMII_TXD1 (alternate board routing)
    }
}

/// Configure the Ethernet MDIO/MDC and USB3300 ULPI pin muxes.
///
/// The HAL owns the GPIO register layout and alternate-function mapping. The
/// pins are intentionally dropped after configuration; their hardware state
/// remains configured for the peripheral.
pub(crate) fn configure_board_pins(
    rcc: &mut pac::RCC,
    gpioa: pac::GPIOA,
    gpiob: pac::GPIOB,
    gpioc: pac::GPIOC,
    gpiod: pac::GPIOD,
    gpioe: pac::GPIOE,
    gpioh: pac::GPIOH,
    gpioi: pac::GPIOI,
) {
    let a = gpioa.split(rcc);
    let b = gpiob.split(rcc);
    let c = gpioc.split(rcc);
    let d = gpiod.split(rcc);
    let e = gpioe.split(rcc);
    let h = gpioh.split(rcc);
    let i = gpioi.split(rcc);

    // XCore407I NAND flash uses FSMC AF12. CLE=A17 (PD12), ALE=A16 (PD11),
    // NCE2=PD7, NWAIT=PD6, NWE=PD5, NOE=PD4, D0..D3=PD14/15/0/1,
    // and D4..D7=PE7..PE10.
    let _nand_pins = (
        d.pd0.into_alternate::<12>().speed(Speed::VeryHigh),
        d.pd1.into_alternate::<12>().speed(Speed::VeryHigh),
        d.pd4.into_alternate::<12>().speed(Speed::VeryHigh),
        d.pd5.into_alternate::<12>().speed(Speed::VeryHigh),
        d.pd6.into_alternate::<12>().speed(Speed::VeryHigh),
        d.pd7.into_alternate::<12>().speed(Speed::VeryHigh),
        d.pd11.into_alternate::<12>().speed(Speed::VeryHigh),
        d.pd12.into_alternate::<12>().speed(Speed::VeryHigh),
        d.pd14.into_alternate::<12>().speed(Speed::VeryHigh),
        d.pd15.into_alternate::<12>().speed(Speed::VeryHigh),
        e.pe7.into_alternate::<12>().speed(Speed::VeryHigh),
        e.pe8.into_alternate::<12>().speed(Speed::VeryHigh),
        e.pe9.into_alternate::<12>().speed(Speed::VeryHigh),
        e.pe10.into_alternate::<12>().speed(Speed::VeryHigh),
    );

    // USB FS host data pins use the internal PHY (AF10).
    let _usb_fs_pins = (
        a.pa11.into_alternate::<10>().speed(Speed::VeryHigh), // OTG_FS_DM
        a.pa12.into_alternate::<10>().speed(Speed::VeryHigh), // OTG_FS_DP
    );

    // XCore407I schematic: PC1 is FS_VBUSEN / OTG_PWR_OUT. The FS port's
    // MIC2025/75 power switch is enabled by driving EN low. PC1 is also
    // routed as Ethernet MDC on this board, so Ethernet MDIO management is
    // intentionally disabled while USB FS host VBUS is enabled.
    // Set the output latch low before enabling the push-pull output driver.
    // Low speed and no pull resistors match the previous register configuration.
    let _usb_fs_vbus = c
        .pc1
        .into_push_pull_output_in_state(PinState::Low)
        .speed(Speed::Low)
        .internal_resistor(Pull::None);

    // USB3300 ULPI: all data/control pins use AF10 except PA4 SOF (AF12).
    // The original firmware selected very-high GPIO speed and no pull resistors.
    let _ulpi_pins = (
        a.pa3.into_alternate::<10>().speed(Speed::VeryHigh),  // D0
        a.pa5.into_alternate::<10>().speed(Speed::VeryHigh),  // CLK
        a.pa4.into_alternate::<12>().speed(Speed::VeryHigh),  // SOF
        b.pb0.into_alternate::<10>().speed(Speed::VeryHigh),  // D1
        b.pb1.into_alternate::<10>().speed(Speed::VeryHigh),  // D2
        b.pb10.into_alternate::<10>().speed(Speed::VeryHigh), // D3
        b.pb11.into_alternate::<10>().speed(Speed::VeryHigh), // D4
        b.pb12.into_alternate::<10>().speed(Speed::VeryHigh), // D5
        b.pb13.into_alternate::<10>().speed(Speed::VeryHigh), // D6
        b.pb5.into_alternate::<10>().speed(Speed::VeryHigh),  // D7
        c.pc0.into_alternate::<10>().speed(Speed::VeryHigh),  // STP
        h.ph4.into_alternate::<10>().speed(Speed::VeryHigh),  // NXT
        i.pi11.into_alternate::<10>().speed(Speed::VeryHigh), // DIR
    );
}

#[cfg(feature = "cpu-cycle-diag")]
#[inline]
pub(crate) fn read_dwt_cycle_count() -> u32 {
    // DWT::cycle_count() performs the volatile register read through cortex-m.
    cortex_m::peripheral::DWT::cycle_count()
}
