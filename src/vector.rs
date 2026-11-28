

use crate::quat::Quat;
use crate::error::QuatError;

/// A high-performance dynamic vector storing quaternary values with 4-to-1 byte packing ratio.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct QuatVec {
    data: Vec<u8>,
    len: usize,
}

impl QuatVec {
    /// Creates a new, empty `QuatVec`.
    pub fn new() -> Self {
        Self {
            data: Vec::new(),
            len: 0,
        }
    }

    #[inline]
pub fn raw_data(&self) -> &[u8] {
    &self.data
}

    /// Creates a `QuatVec` with preallocated capacity for a given number of quats.
    pub fn with_capacity(capacity: usize) -> Self {
        let byte_capacity = (capacity + 3) / 4;
        Self {
            data: Vec::with_capacity(byte_capacity),
            len: 0,
        }
    }

    /// Returns the number of quats stored in the vector.
    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    /// Returns `true` if the vector contains no quats.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Appends a Quat to the back of the vector.
    pub fn push(&mut self, q: Quat) {
        let byte_idx = self.len / 4;
        let quat_idx = self.len % 4;
        let shift = (quat_idx * 2) as u8;

        if byte_idx >= self.data.len() {
            self.data.push(0);
        }

        self.data[byte_idx] |= q.value() << shift;
        self.len += 1;
    }

    #[inline]
pub fn raw_data_mut(&mut self) -> &mut [u8] {
    &mut self.data
}

    /// Retrieves a Quat at the specified index safely.
    pub fn get(&self, index: usize) -> Result<Quat, QuatError> {
        if index >= self.len {
            return Err(QuatError::IndexOutOfBounds { 
                index, 
                max: self.len.saturating_sub(1) 
            });
        }
        let byte_idx = index / 4;
        let quat_idx = index % 4;
        let shift = (quat_idx * 2) as u8;
        let val = (self.data[byte_idx] >> shift) & 0b11;
        // Safety: `index < self.len` was verified above so `byte_idx` is in bounds,
        // and masking with `0b11` guarantees `val` is in `0..=3`.
        Ok(unsafe { Quat::new_unchecked(val) })
    }

    /// Updates a Quat at the specified index.
    pub fn set(&mut self, index: usize, q: Quat) -> Result<(), QuatError> {
        if index >= self.len {
            return Err(QuatError::IndexOutOfBounds { 
                index, 
                max: self.len.saturating_sub(1) 
            });
        }
        let byte_idx = index / 4;
        let quat_idx = index % 4;
        let shift = (quat_idx * 2) as u8;

        self.data[byte_idx] &= !(0b11 << shift);
        self.data[byte_idx] |= q.value() << shift;
        Ok(())
    }
}

impl Default for QuatVec {
    fn default() -> Self {
        Self::new()
    }
}

impl FromIterator<Quat> for QuatVec {
    fn from_iter<T: IntoIterator<Item = Quat>>(iter: T) -> Self {
        let mut vec = Self::new();
        for q in iter {
            vec.push(q);
        }
        vec
    }
}

/// Zero-copy immutable view over packed quaternary data with explicit quat length.
/// Solves tail-byte ambiguity when `len` is not a multiple of 4.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QuatSlice<'a> {
    data: &'a [u8],
    len: usize,
}

impl<'a> QuatSlice<'a> {
    /// Creates a new `QuatSlice` validating that `data` has enough bytes for `len` quats.
    pub fn new(data: &'a [u8], len: usize) -> Result<Self, QuatError> {
        let required_bytes = (len + 3) / 4;
        if data.len() < required_bytes {
            return Err(QuatError::LengthMismatch {
                expected: required_bytes,
                found: data.len(),
            });
        }
        Ok(Self {
            data: &data[..required_bytes],
            len,
        })
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn raw_bytes(&self) -> &'a [u8] {
        self.data
    }

    #[inline]
    pub fn get(&self, index: usize) -> Result<Quat, QuatError> {
        if index >= self.len {
            return Err(QuatError::IndexOutOfBounds {
                index,
                max: self.len.saturating_sub(1),
            });
        }
        let byte_idx = index / 4;
        let shift = ((index % 4) * 2) as u8;
        let val = (self.data[byte_idx] >> shift) & 0b11;
        // Safety: masked with 0b11, strictly in 0..=3
        Ok(unsafe { Quat::new_unchecked(val) })
    }
}

impl QuatVec {
    /// Returns a zero-copy `QuatSlice` view of the entire vector.
    #[inline]
    pub fn as_slice(&self) -> QuatSlice<'_> {
        QuatSlice {
            data: &self.data,
            len: self.len,
        }
    }

    /// Creates a `QuatVec` of length `len` filled with a single `Quat` value.
    pub fn full(val: Quat, len: usize) -> Self {
        let byte_len = (len + 3) / 4;
        let v = val.value();
        let packed_byte = v | (v << 2) | (v << 4) | (v << 6);
        let mut data = vec![packed_byte; byte_len];

        // Clear unused padding bits in the final byte
        let rem = len % 4;
        if rem != 0 && byte_len > 0 {
            let valid_bits = (rem * 2) as u8;
            let mask = (1u8 << valid_bits) - 1;
            data[byte_len - 1] &= mask;
        }

        Self { data, len }
    }

    /// Element-wise Post conjunction (minimum) between two vectors.
    pub fn vec_min(&self, rhs: &Self) -> Result<Self, QuatError> {
        if self.len != rhs.len {
            return Err(QuatError::LengthMismatch {
                expected: self.len,
                found: rhs.len,
            });
        }
        let mut out = vec![0u8; self.data.len()];
        crate::simd::QuatSimd::bulk_min(&self.data, &rhs.data, &mut out);
        Ok(Self {
            data: out,
            len: self.len,
        })
    }

    /// Element-wise Post disjunction (maximum) between two vectors.
    pub fn vec_max(&self, rhs: &Self) -> Result<Self, QuatError> {
        if self.len != rhs.len {
            return Err(QuatError::LengthMismatch {
                expected: self.len,
                found: rhs.len,
            });
        }
        let mut out = Self::with_capacity(self.len);
        for i in 0..self.len {
            let a = self.get(i)?;
            let b = rhs.get(i)?;
            out.push(a.max(b));
        }
        Ok(out)
    }

    /// Quaternary inner product using Łukasiewicz T-norm (meet) and S-norm (join):
    /// dot(a, b) = max_i ( t_norm_lukasiewicz(a[i], b[i]) )
    pub fn dot_lukasiewicz(&self, rhs: &Self) -> Result<Quat, QuatError> {
        if self.len != rhs.len {
            return Err(QuatError::LengthMismatch {
                expected: self.len,
                found: rhs.len,
            });
        }
        let mut acc = Quat::ZERO;
        for i in 0..self.len {
            let prod = self.get(i)?.t_norm_lukasiewicz(rhs.get(i)?);
            acc = acc.s_norm_lukasiewicz(prod);
            if acc == Quat::THREE {
                // Early exit: THREE is the absorbing top element in [0..=3]
                break;
            }
        }
        Ok(acc)
    }

    /// Hamming distance: counts the number of positions where two `QuatVec`s differ.
    pub fn hamming_distance(&self, rhs: &Self) -> Result<usize, QuatError> {
        if self.len != rhs.len {
            return Err(QuatError::LengthMismatch {
                expected: self.len,
                found: rhs.len,
            });
        }
        let mut dist = 0usize;
        let full_bytes = self.len / 4;

        for i in 0..full_bytes {
            let diff = self.data[i] ^ rhs.data[i];
            // Collapse each 2-bit pair into 1 bit indicating difference
            let pair_diff = (diff | (diff >> 1)) & 0b0101_0101;
            dist += pair_diff.count_ones() as usize;
        }

        for i in (full_bytes * 4)..self.len {
            if self.get(i)? != rhs.get(i)? {
                dist += 1;
            }
        }
        Ok(dist)
    }
}

/// Zero-copy read-only view over packed quaternary elements (`2 bits` per quat).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QuatView<'a> {
    data: &'a [u8],
    len: usize,
}

impl<'a> QuatView<'a> {
    /// Constructs a `QuatView` from a byte slice and an explicit element count (`len` quats).
    pub fn new(data: &'a [u8], len: usize) -> Result<Self, QuatError> {
        let needed = (len + 3) / 4;
        if data.len() < needed {
            return Err(QuatError::LengthMismatch {
                expected: needed,
                found: data.len(),
            });
        }
        Ok(Self {
            data: &data[..needed],
            len,
        })
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn raw_bytes(&self) -> &'a [u8] {
        self.data
    }

    #[inline]
    pub fn get(&self, index: usize) -> Result<Quat, QuatError> {
        if index >= self.len {
            return Err(QuatError::IndexOutOfBounds {
                index,
                max: self.len.saturating_sub(1),
            });
        }
        let byte_idx = index / 4;
        let shift = ((index % 4) * 2) as u8;
        let val = (self.data[byte_idx] >> shift) & 0b11;
        // Safety: masked to 2 bits (`0..=3`).
        Ok(unsafe { Quat::new_unchecked(val) })
    }
}

/// Zero-copy mutable view over packed quaternary elements (`2 bits` per quat).
#[derive(Debug, PartialEq, Eq)]
pub struct QuatMutView<'a> {
    data: &'a mut [u8],
    len: usize,
}

impl<'a> QuatMutView<'a> {
    /// Constructs a `QuatMutView` from a mutable byte slice and an explicit quat count (`len`).
    pub fn new(data: &'a mut [u8], len: usize) -> Result<Self, QuatError> {
        let needed = (len + 3) / 4;
        if data.len() < needed {
            return Err(QuatError::LengthMismatch {
                expected: needed,
                found: data.len(),
            });
        }
        Ok(Self {
            data: &mut data[..needed],
            len,
        })
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn as_view(&self) -> QuatView<'_> {
        QuatView {
            data: self.data,
            len: self.len,
        }
    }

    #[inline]
    pub fn get(&self, index: usize) -> Result<Quat, QuatError> {
        self.as_view().get(index)
    }

    #[inline]
    pub fn set(&mut self, index: usize, q: Quat) -> Result<(), QuatError> {
        if index >= self.len {
            return Err(QuatError::IndexOutOfBounds {
                index,
                max: self.len.saturating_sub(1),
            });
        }
        let byte_idx = index / 4;
        let shift = ((index % 4) * 2) as u8;
        self.data[byte_idx] &= !(0b11 << shift);
        self.data[byte_idx] |= q.value() << shift;
        Ok(())
    }
}

impl QuatVec {
    /// Returns a zero-copy immutable `QuatView`.
    #[inline]
    pub fn as_view(&self) -> QuatView<'_> {
        QuatView {
            data: &self.data,
            len: self.len,
        }
    }

    /// Returns a zero-copy mutable `QuatMutView`.
    #[inline]
    pub fn as_mut_view(&mut self) -> QuatMutView<'_> {
        QuatMutView {
            data: &mut self.data,
            len: self.len,
        }
    }
}