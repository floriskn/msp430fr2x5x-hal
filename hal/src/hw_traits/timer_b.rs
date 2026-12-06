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
            B, $TBx, $tbx, $tbxctl, $tbxex, $tbxiv, $tbxr, $txclr, $txifg, $txidex, $txie, $txssel,
            $([$CCRn, $tbxcctln, $tbxccrn]),*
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
    };
}
#[allow(unused_imports)]
pub(crate) use timer_b_impl;
