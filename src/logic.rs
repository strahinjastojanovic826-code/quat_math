//! Bitwise logical operators (`Not`, `BitAnd`, `BitOr`, `BitXor`) for `Quat`.
//!
//! # Safety Invariants
//!
//! - `Not::not` masks `!self.value()` with `0b11`, keeping the result strictly in `0..=3`.
//! - `BitAnd::bitand`, `BitOr::bitor`, and `BitXor::bitxor` operate on two `Quat` operands whose
//!   values already lie in `0..=3` (upper 6 bits are `0`), so bitwise `&`, `|`, and `^`
//!   never set any bit outside the lower 2 bits (`0..=3`).

use crate::quat::Quat;
use std::ops::{BitAnd, BitOr, BitXor, Not};

impl Not for Quat {
    type Output = Self;

    #[inline]
    fn not(self) -> Self::Output {
        unsafe { Quat::new_unchecked(!self.value() & 0b11) }
    }
}

impl BitAnd for Quat {
    type Output = Self;

    #[inline]
    fn bitand(self, rhs: Self) -> Self::Output {
        unsafe { Quat::new_unchecked(self.value() & rhs.value()) }
    }
}

impl BitOr for Quat {
    type Output = Self;

    #[inline]
    fn bitor(self, rhs: Self) -> Self::Output {
        unsafe { Quat::new_unchecked(self.value() | rhs.value()) }
    }
}

impl BitXor for Quat {
    type Output = Self;

    #[inline]
    fn bitxor(self, rhs: Self) -> Self::Output {
        unsafe { Quat::new_unchecked(self.value() ^ rhs.value()) }
    }
}