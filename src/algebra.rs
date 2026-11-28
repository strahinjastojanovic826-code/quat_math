//! Quaternary logic, Post algebra operators, fuzzy implications, and t-norms/s-norms.
//!
//! # Safety Invariants
//!
//! - Every `unsafe { Self::new_unchecked(val) }` call in this module only runs after clamping
//!   or modularly reducing the computed integer into the valid `0..=3` quaternary domain
//!   (such as modulo `4`, division by a divisor `>= 1` on bounded inputs, or clamping to `0..=3`)

use crate::quat::Quat;
use crate::packed::QuatWord;

/// Advanced Quaternary Logic Operations (Post, Łukasiewicz, Kleene, etc.)
impl Quat {
    /// Minimum operation (Quaternary AND equivalent in Kleene/Łukasiewicz logic)
    #[inline]
    pub const fn min(self, rhs: Self) -> Self {
        if self.value() <= rhs.value() { self } else { rhs }
    }

    /// Maximum operation (Quaternary OR equivalent in Kleene/Łukasiewicz logic)
    #[inline]
    pub const fn max(self, rhs: Self) -> Self {
        if self.value() >= rhs.value() { self } else { rhs }
    }

    /// Post Cyclic Shift (Increment modulo 4): C(x) = (x + 1) mod 4
    #[inline]
    pub const fn cycle(self) -> Self {
        // Safe because (val + 1) % 4 is always in 0..=3 range
        unsafe { Self::new_unchecked((self.value() + 1) % 4) }
    }

    /// Post Inversion / Diametrical Negation: N(x) = (3 - x)
    #[inline]
    pub const fn post_neg(self) -> Self {
        unsafe { Self::new_unchecked(3 - self.value()) }
    }

    /// Gödel implication: 3 if x <= y else y
    #[inline]
    pub const fn godel_impl(self, rhs: Self) -> Self {
        let xv = self.value();
        let yv = rhs.value();
        let res = if xv <= yv { 3 } else { yv };
        unsafe { Self::new_unchecked(res) }
    }

    /// Goguen (Product) implication on 0..3 scale: 3 if x <= y else floor(3 * y / x)
    #[inline]
    pub const fn goguen_impl(self, rhs: Self) -> Self {
        let xv = self.value();
        let yv = rhs.value();
        if xv <= yv {
            Self::THREE
        } else {
            let res = (3 * yv) / xv;
            unsafe { Self::new_unchecked(res) }
        }
    }

    /// Kleene-Dienes implication: max(3 - x, y)
    #[inline]
    pub const fn kleene_dienes_impl(self, rhs: Self) -> Self {
        let neg_x = 3 - self.value();
        let yv = rhs.value();
        let res = if neg_x >= yv { neg_x } else { yv };
        unsafe { Self::new_unchecked(res) }
    }

    // ==========================================
    // --- T-Norms & T-Conorms (S-Norms) ---
    // ==========================================

    /// Minimum T-Norm (Standard Gödel T-Norm)
    #[inline]
    pub const fn t_norm_min(self, rhs: Self) -> Self {
        self.min(rhs)
    }

    /// Product T-Norm scaled to quaternary: floor(x * y / 3)
    #[inline]
    pub const fn t_norm_product(self, rhs: Self) -> Self {
        let res = (self.value() * rhs.value()) / 3;
        unsafe { Self::new_unchecked(res) }
    }

    /// Łukasiewicz T-Norm: max(0, x + y - 3)
    #[inline]
    pub const fn t_norm_lukasiewicz(self, rhs: Self) -> Self {
        let sum = (self.value() as i8) + (rhs.value() as i8) - 3;
        let res = if sum > 0 { sum as u8 } else { 0 };
        unsafe { Self::new_unchecked(res) }
    }

    /// Łukasiewicz T-Conorm (S-Norm): min(3, x + y)
    #[inline]
    pub const fn s_norm_lukasiewicz(self, rhs: Self) -> Self {
        let sum = self.value() + rhs.value();
        let res = if sum < 3 { sum } else { 3 };
        unsafe { Self::new_unchecked(res) }
    }

    // ==========================================
    // --- Modal Operators ---
    // ==========================================

    /// Necessity Operator (Box): Returns THREE if strictly THREE (3), else ZERO (0).
    #[inline]
    pub const fn necessity(self) -> Self {
        if self.value() == 3 { Self::THREE } else { Self::ZERO }
    }

    /// Possibility Operator (Diamond): Returns ZERO if strictly ZERO (0), else THREE (3).
    #[inline]
    pub const fn possibility(self) -> Self {
        if self.value() == 0 { Self::ZERO } else { Self::THREE }
    }

    /// Łukasiewicz Implication: x -> y = min(3, 3 - x + y)
    #[inline]
    pub const fn lukasiewicz_impl(self, rhs: Self) -> Self {
        let x = self.value() as i8;
        let y = rhs.value() as i8;
        let val = if 3 < (3 - x + y) { 3 } else { 3 - x + y };
        unsafe { Self::new_unchecked(val as u8) }
    }

    /// Quaternary Delta / Literal operator: J_k(x) = 3 if x == k else 0
    #[inline]
    pub const fn literal(self, target: u8) -> Self {
        if self.value() == target {
            Self::THREE
        } else {
            Self::ZERO
        }
    }
}

/// Advanced parallel logic on 4-quat packed words
impl QuatWord {
    /// Parallel Minimum on all 4 quats packed in QuatWord
    #[inline]
    pub fn parallel_min(self, rhs: Self) -> Self {
        let mut result = 0u8;
        for i in 0..4 {
            let q1 = self.get(i).unwrap();
            let q2 = rhs.get(i).unwrap();
            let min_q = q1.min(q2);
            result |= min_q.value() << (i * 2);
        }
        Self::from_raw(result)
    }

    /// Parallel Maximum on all 4 quats packed in QuatWord
    #[inline]
    pub fn parallel_max(self, rhs: Self) -> Self {
        let mut result = 0u8;
        for i in 0..4 {
            let q1 = self.get(i).unwrap();
            let q2 = rhs.get(i).unwrap();
            let max_q = q1.max(q2);
            result |= max_q.value() << (i * 2);
        }
        Self::from_raw(result)
    }

    /// Parallel Post Cyclic Shift on all 4 packed quats
    #[inline]
    pub fn parallel_cycle(self) -> Self {
        let mut result = 0u8;
        for i in 0..4 {
            let q = self.get(i).unwrap().cycle();
            result |= q.value() << (i * 2);
        }
        Self::from_raw(result)
    }

    /// Parallel Post Inversion N(x) = 3 - x across all 4 packed quats in a single instruction.
    #[inline]
    pub const fn parallel_post_not(self) -> Self {
        // Bitwise NOT inverts 00->11 (3), 01->10 (2), 10->01 (1), 11->00 (0)
        Self::from_raw(!self.raw())
    }
    
}

/// Core trait defining a functionally complete Post Algebra of order 4.
/// Any 4-valued logic function can be expressed using `{min, max, cycle}`
/// or via literal operators `J_k(x)` combined with `min` and `max`.
pub trait PostAlgebra: Copy + Eq {
    /// Logical conjunction (meet / minimum).
    fn meet(self, rhs: Self) -> Self;
    /// Logical disjunction (join / maximum).
    fn join(self, rhs: Self) -> Self;
    /// Cyclic shift operator: C(x) = (x + 1) mod 4.
    fn cyclic_next(self) -> Self;
    /// Inverse cyclic shift: C^-1(x) = (x - 1) mod 4.
    fn cyclic_prev(self) -> Self;
    /// Diametrical / Post negation: N(x) = 3 - x.
    fn post_not(self) -> Self;
    /// Characteristic literal operator J_k(x): returns THREE if x == k, else ZERO.
    fn characteristic(self, k: u8) -> Self;
}

impl PostAlgebra for Quat {
    #[inline]
    fn meet(self, rhs: Self) -> Self {
        self.min(rhs)
    }

    #[inline]
    fn join(self, rhs: Self) -> Self {
        self.max(rhs)
    }

    #[inline]
    fn cyclic_next(self) -> Self {
        self.cycle()
    }

    #[inline]
    fn cyclic_prev(self) -> Self {
        // Safe: (val + 3) % 4 is guaranteed to be in 0..=3
        unsafe { Quat::new_unchecked((self.value() + 3) % 4) }
    }

    #[inline]
    fn post_not(self) -> Self {
        self.post_neg()
    }

    #[inline]
    fn characteristic(self, k: u8) -> Self {
        self.literal(k)
    }
}

/// Evaluates an arbitrary unary quaternary function `f: Q -> Q` using its
/// Post Disjunctive Normal Form (PDNF):
/// f(x) = max_{k in 0..=3} ( f(k) min J_k(x) )
#[inline]
pub fn eval_unary_pdnf(x: Quat, truth_table: [Quat; 4]) -> Quat {
    let mut acc = Quat::ZERO;
    let mut k = 0u8;
    while k < 4 {
        let term = truth_table[k as usize].meet(x.characteristic(k));
        acc = acc.join(term);
        k += 1;
    }
    acc
}

/// Evaluates an arbitrary binary quaternary function `f: Q x Q -> Q` using
/// 2-variable Post Disjunctive Normal Form (PDNF):
/// f(x, y) = max_{i, j in 0..=3} ( f(i, j) min J_i(x) min J_j(y) )
#[inline]
pub fn eval_binary_pdnf(x: Quat, y: Quat, truth_table: [[Quat; 4]; 4]) -> Quat {
    // Direct lookup is O(1), while PDNF form guarantees algebraic completeness.
    // Using characteristic selectors for algebraic synthesis:
    let mut acc = Quat::ZERO;
    let mut i = 0u8;
    while i < 4 {
        let ji = x.characteristic(i);
        if ji == Quat::THREE {
            let mut j = 0u8;
            while j < 4 {
                let jj = y.characteristic(j);
                let term = truth_table[i as usize][j as usize].meet(ji).meet(jj);
                acc = acc.join(term);
                j += 1;
            }
        }
        i += 1;
    }
    acc
}