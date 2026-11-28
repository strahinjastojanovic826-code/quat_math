use crate::error::QuatError;
use crate::quat::Quat;
use crate::vector::QuatVec;

/// A 2D matrix of quaternary values stored in row-major order with 4-to-1 byte packing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct QuatMatrix {
    rows: usize,
    cols: usize,
    data: QuatVec,
}

impl QuatMatrix {
    /// Creates a new `QuatMatrix` initialized to `Quat::ZERO`.
    pub fn zeros(rows: usize, cols: usize) -> Self {
        Self {
            rows,
            cols,
            data: QuatVec::full(Quat::ZERO, rows * cols),
        }
    }

    /// Creates a new `QuatMatrix` filled with a given `Quat` value.
    pub fn full(rows: usize, cols: usize, val: Quat) -> Self {
        Self {
            rows,
            cols,
            data: QuatVec::full(val, rows * cols),
        }
    }

    /// Creates a `QuatMatrix` from an existing flat `QuatVec` in row-major order.
    pub fn from_vec(rows: usize, cols: usize, data: QuatVec) -> Result<Self, QuatError> {
        let expected = rows * cols;
        if data.len() != expected {
            return Err(QuatError::LengthMismatch {
                expected,
                found: data.len(),
            });
        }
        Ok(Self { rows, cols, data })
    }

    #[inline]
    pub fn rows(&self) -> usize {
        self.rows
    }

    #[inline]
    pub fn cols(&self) -> usize {
        self.cols
    }

    #[inline]
    pub fn as_vec(&self) -> &QuatVec {
        &self.data
    }

    #[inline]
    fn flat_index(&self, row: usize, col: usize) -> Result<usize, QuatError> {
        if row >= self.rows {
            return Err(QuatError::IndexOutOfBounds {
                index: row,
                max: self.rows.saturating_sub(1),
            });
        }
        if col >= self.cols {
            return Err(QuatError::IndexOutOfBounds {
                index: col,
                max: self.cols.saturating_sub(1),
            });
        }
        Ok(row * self.cols + col)
    }

    /// Safely retrieves the element at `(row, col)`.
    #[inline]
    pub fn get(&self, row: usize, col: usize) -> Result<Quat, QuatError> {
        let idx = self.flat_index(row, col)?;
        self.data.get(idx)
    }

    /// Safely sets the element at `(row, col)`.
    #[inline]
    pub fn set(&mut self, row: usize, col: usize, val: Quat) -> Result<(), QuatError> {
        let idx = self.flat_index(row, col)?;
        self.data.set(idx, val)
    }

    /// Returns the transposed matrix (`cols x rows`).
    pub fn transpose(&self) -> Self {
        let mut out = Self::zeros(self.cols, self.rows);
        for r in 0..self.rows {
            for c in 0..self.cols {
                if let Ok(val) = self.get(r, c) {
                    let _ = out.set(c, r, val);
                }
            }
        }
        out
    }

    /// Element-wise Post conjunction (minimum) of two matrices of identical dimensions.
    pub fn elem_min(&self, rhs: &Self) -> Result<Self, QuatError> {
        if self.rows != rhs.rows || self.cols != rhs.cols {
            return Err(QuatError::LengthMismatch {
                expected: self.rows * self.cols,
                found: rhs.rows * rhs.cols,
            });
        }
        let data = self.data.vec_min(&rhs.data)?;
        Ok(Self {
            rows: self.rows,
            cols: self.cols,
            data,
        })
    }

    /// Element-wise Post disjunction (maximum) of two matrices of identical dimensions.
    pub fn elem_max(&self, rhs: &Self) -> Result<Self, QuatError> {
        if self.rows != rhs.rows || self.cols != rhs.cols {
            return Err(QuatError::LengthMismatch {
                expected: self.rows * self.cols,
                found: rhs.rows * rhs.cols,
            });
        }
        let data = self.data.vec_max(&rhs.data)?;
        Ok(Self {
            rows: self.rows,
            cols: self.cols,
            data,
        })
    }

    /// Post / Kleene matrix multiplication (Max-Min composition):
    /// C[i, j] = max_k ( min(A[i, k], B[k, j]) )
    pub fn matmul_post(&self, rhs: &Self) -> Result<Self, QuatError> {
        if self.cols != rhs.rows {
            return Err(QuatError::LengthMismatch {
                expected: self.cols,
                found: rhs.rows,
            });
        }
        let mut out = Self::zeros(self.rows, rhs.cols);
        for i in 0..self.rows {
            for j in 0..rhs.cols {
                let mut acc = Quat::ZERO;
                for k in 0..self.cols {
                    let a = self.get(i, k)?;
                    let b = rhs.get(k, j)?;
                    acc = acc.max(a.min(b));
                    if acc == Quat::THREE {
                        break; // Absorbing maximum reached
                    }
                }
                out.set(i, j, acc)?;
            }
        }
        Ok(out)
    }

    /// Łukasiewicz matrix multiplication (S-norm / T-norm composition):
    /// C[i, j] = s_norm_k ( t_norm_lukasiewicz(A[i, k], B[k, j]) )
    pub fn matmul_lukasiewicz(&self, rhs: &Self) -> Result<Self, QuatError> {
        if self.cols != rhs.rows {
            return Err(QuatError::LengthMismatch {
                expected: self.cols,
                found: rhs.rows,
            });
        }
        let mut out = Self::zeros(self.rows, rhs.cols);
        for i in 0..self.rows {
            for j in 0..rhs.cols {
                let mut acc = Quat::ZERO;
                for k in 0..self.cols {
                    let a = self.get(i, k)?;
                    let b = rhs.get(k, j)?;
                    let prod = a.t_norm_lukasiewicz(b);
                    acc = acc.s_norm_lukasiewicz(prod);
                    if acc == Quat::THREE {
                        break;
                    }
                }
                out.set(i, j, acc)?;
            }
        }
        Ok(out)
    }

    /// Matrix-vector multiplication under Post (Max-Min) algebra:
    /// y[i] = max_k ( min(A[i, k], x[k]) )
    pub fn matvec_post(&self, vec: &QuatVec) -> Result<QuatVec, QuatError> {
        if self.cols != vec.len() {
            return Err(QuatError::LengthMismatch {
                expected: self.cols,
                found: vec.len(),
            });
        }
        let mut out = QuatVec::with_capacity(self.rows);
        for i in 0..self.rows {
            let mut acc = Quat::ZERO;
            for k in 0..self.cols {
                let a = self.get(i, k)?;
                let x = vec.get(k)?;
                acc = acc.max(a.min(x));
                if acc == Quat::THREE {
                    break;
                }
            }
            out.push(acc);
        }
        Ok(out)
    }
}