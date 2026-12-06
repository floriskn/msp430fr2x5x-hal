#[allow(unused_imports)] // The device modules import the shared traits through this
pub use crate::hw_traits::timer_base::*;

/// Accessors of the TBxCTL fields that Timer_A lacks: CNTL and TBCLGRP (SLAU445I Table 14-6, p. 409;
/// SLAU445I 14.1.1, p. 391)
pub trait TimerBBase: TimerBase {
    /// Set the counter length (CNTL: 0 = 16-bit, 1 = 12-bit, 2 = 10-bit, 3 = 8-bit)
    fn set_cntl(&self, cntl: u8);
    /// Set the compare latch grouping (TBCLGRP: 0 = none, 1 = pairs, 2 = triples, 3 = all; SLAU445I
    /// Table 14-3, p. 400)
    fn set_tbclgrp(&self, tbclgrp: u8);
}

/// The compare latch of a Timer_B capture/compare register, which Timer_A lacks (SLAU445I 14.1.1, p. 391)
#[allow(dead_code)] // For PWM on Timer_B, which buffers its duty cycle writes in the compare latch
pub trait CompareLatch<C>: CCRn<C> {
    /// Set when the compare latch loads (CLLD: 0 = at once, 1 = when the timer counts to 0, 2 = also when
    /// it counts to the top in up/down mode, 3 = when it counts to the old latch value; SLAU445I
    /// Table 14-2, p. 400; SLAU445I Table 14-8, p. 411). In up mode 1 and 2 load at once on the
    /// MSP430FR2x5x and MSP430FR247x (SLAZ695J TB25, p. 11; SLAZ726B TB25, p. 8).
    fn set_clld(&self, clld: u8);
    /// When the compare latch loads, see [`CompareLatch::set_clld`]
    fn clld_rd(&self) -> u8;
}

// Timer_B adds the compare latches (CLLD) and the counter length (CNTL) to the shared features
// (SLAU445I 14.1.1, p. 391). Timer_B is on the MSP430FR2x5x (SLASEC4D 6.10.9, p. 73) and the MSP430FR247x
// (SLASEO7C Table 9-15, p. 59).
#[allow(unused_macros)] // Not every device has a Timer_B
macro_rules! timer_b_impl {
    (
        $TBx:ident, $tbx:ident, $tbxctl:ident, $tbxex:ident, $tbxiv:ident, $tbxr:ident, // Timer registers
        $txclr:ident, $txifg:ident, $txidex:ident, $txie:ident, $txssel:ident, // Register field names
        $([$CCRn:ident, $tbxcctln:ident, $tbxccrn:ident]),* // CCR registers
    ) => {
        $crate::hw_traits::timer_base::timer_base_impl!(
            $TBx, $tbxctl, $tbxex, $tbxiv, $tbxr, $txclr, $txifg, $txidex, $txie, $txssel
        );

        impl $crate::hw_traits::timer_b::TimerBBase for $TBx {
            // CNTL in TBxCTL (SLAU445I Table 14-6, p. 409)
            #[inline(always)]
            fn set_cntl(&self, cntl: u8) {
                self.$tbxctl().modify(|_, w| unsafe { w.cntl().bits(cntl) });
            }

            // TBCLGRP in TBxCTL (SLAU445I Table 14-6, p. 409)
            #[inline(always)]
            fn set_tbclgrp(&self, tbclgrp: u8) {
                self.$tbxctl().modify(|_, w| unsafe { w.tbclgrp().bits(tbclgrp) });
            }
        }

        impl $crate::timer::TimerB for $TBx {}

        $(
            $crate::hw_traits::timer_base::ccrn_impl!($TBx, $tbxctl, $CCRn, $tbxcctln, $tbxccrn, {
                // TBxCCRn (SLAU445I Table 14-9, p. 413). Unlike Timer_A the timer keeps running: new values
                // are buffered in the compare latches (SLAU445I 14.2.4.2.1, p. 400).
                #[inline(always)]
                fn set_ccrn(&self, count: u16) {
                    self.$tbxccrn().write(|w| unsafe { w.bits(count) });
                }
            });

            impl $crate::hw_traits::timer_b::CompareLatch<$CCRn> for $TBx {
                // CLLD in TBxCCTLn (SLAU445I Table 14-8, p. 411)
                #[inline(always)]
                fn set_clld(&self, clld: u8) {
                    self.$tbxcctln().modify(|_, w| unsafe { w.clld().bits(clld) });
                }

                #[inline(always)]
                fn clld_rd(&self) -> u8 { self.$tbxcctln().read().clld().bits() }
            }
        )*
    };
}
#[allow(unused_imports)]
pub(crate) use timer_b_impl;
