#[allow(unused_imports)] // The device modules import the shared traits through this
pub use crate::hw_traits::timer_base::*;

// Timer_A has no features beyond the shared ones that the HAL uses (its SCCI bit, which Timer_B lacks,
// goes unused: SLAU445I 14.1.1, p. 391). Its capture/compare registers aren't buffered, so it differs from
// Timer_B in `set_ccrn`, `set_clld` and `clld_rd`. The MSP430FR2x5x has no Timer_A, only Timer0_B3 to
// Timer3_B7 (SLASEC4D 6.10.9, p. 73).
#[allow(unused_macros)] // Not every device has a Timer_A
macro_rules! timer_a_impl {
    (
        $TAx:ident, $tax:ident, $taxctl:ident, $taxex:ident, $taxiv:ident, $taxr:ident, // Timer registers
        $txclr:ident, $txifg:ident, $txidex:ident, $txie:ident, $txssel:ident, // Register field names
        $([$CCRn:ident, $taxcctln:ident, $taxccrn:ident]),* // CCR registers
    ) => {
        $crate::hw_traits::timer_base::timer_base_impl!(
            $TAx, $taxctl, $taxex, $taxiv, $taxr, $txclr, $txifg, $txidex, $txie, $txssel
        );

        $($crate::hw_traits::timer_base::ccrn_impl!($TAx, $taxctl, $CCRn, $taxcctln, $taxccrn, {
            // TAxCCRn (SLAU445I Table 13-7, p. 388). "In Compare mode, the timer should be stopped by writing
            // the MC bits to zero (MC = 0) before writing new data to TAxCCRn" (SLAU445I 13.2.4.2, p. 376).
            #[inline(always)]
            fn set_ccrn(&self, count: u16) {
                $crate::hw_traits::timer_base::timer_stopped!(self.$taxctl(), {
                    self.$taxccrn().write(|w| unsafe { w.bits(count) })
                });
            }

            // No compare latch: TAxCCRn loads at once, as CLLD = 0 on a Timer_B (SLAU445I 14.1.1, p. 391)
            #[inline(always)]
            fn set_clld(&self, _clld: u8) {}

            #[inline(always)]
            fn clld_rd(&self) -> u8 { 0 }
        });)*
    };
}
#[allow(unused_imports)]
pub(crate) use timer_a_impl;
