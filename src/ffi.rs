//! C-compatible FFI layer (`extern "C"`) and optional Python (`PyO3`) bindings for `quat_math`.
//!
//! # Safety Invariants
//!
//! - Every `extern "C"` entry point wraps panicking code in `std::panic::catch_unwind` so Rust
//!   panics never unwind across the FFI boundary into C, C++, C#, or Python.
//! - Raw pointers (`ptr`, `data`, `input_ptr`, `output_ptr`, `out_*`) passed across FFI must be
//!   properly aligned and valid for reads/writes of the stated length (`len` / `byte_len`) when
//!   non-null; null output/handle pointers are explicitly checked and return `-1`.
//! - Any `Quat::new_unchecked` call on raw FFI inputs assumes the caller provides valid 2-bit
//!   quaternary values (`0..=3`), while `Quat::new` validates inputs and rejects values `>= 4`
//!   with `-1`.
//! - Pointers returned by `quat_vec_get_data_buffer` borrow internal `QuatVec` memory and remain
//!   valid only while the `QuatVec` is neither mutated nor freed via `quat_vec_free`

use crate::quat::Quat;
use crate::vector::QuatVec;
use std::os::raw::{c_int, c_uchar};
use std::panic::catch_unwind;

// ==========================================
// 1. Bezbedne aritmetičke operacije (sa catch_unwind)
// ==========================================

#[unsafe(no_mangle)]
pub extern "C" fn quat_add(a: c_uchar, b: c_uchar, out: *mut c_uchar) -> c_int {
    let result = catch_unwind(|| {
        unsafe {
        let q1 = Quat::new_unchecked(a);
        let q2 = Quat::new_unchecked(b);
        (q1 + q2).value()
       }
    });

    match result {
        Ok(val) => {
            unsafe { *out = val; }
            0
        }
        Err(_) => -1, // Došlo je do panike u Rust-u
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn quat_mul(a: c_uchar, b: c_uchar, out: *mut c_uchar) -> c_int {
    let result = catch_unwind(|| {
        unsafe {
        let q1 = Quat::new_unchecked(a);
        let q2 = Quat::new_unchecked(b);
        (q1 * q2).value()
        }
    });

    match result {
        Ok(val) => {
            unsafe { *out = val; }
            0
        }
        Err(_) => -1,
    }
}

// ==========================================
// 2. Upravljanje QuatVec kontejnerom
// ==========================================

#[unsafe(no_mangle)]
pub extern "C" fn quat_vec_new() -> *mut QuatVec {
    Box::into_raw(Box::new(QuatVec::new()))
}

#[unsafe(no_mangle)]
pub extern "C" fn quat_vec_free(ptr: *mut QuatVec) {
    if !ptr.is_null() {
        unsafe { let _ = Box::from_raw(ptr); }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn quat_vec_len(ptr: *const QuatVec, out_len: *mut usize) -> c_int {
    if ptr.is_null() || out_len.is_null() { return -1; }
    unsafe {
        *out_len = (*ptr).len();
    }
    0
}

/// Bezbedno dodavanje niza vrednosti odjednom (Bulk push)
#[unsafe(no_mangle)]
pub extern "C" fn quat_vec_push_bulk(ptr: *mut QuatVec, data: *const c_uchar, len: usize) -> c_int {
    if ptr.is_null() || data.is_null() { return -1; }
    
    let result = catch_unwind(|| {
        let slice = unsafe { std::slice::from_raw_parts(data, len) };
        let vec = unsafe { &mut *ptr };
        for &val in slice {
            let q = Quat::new(val)?;
            vec.push(q);
        }
        Ok::<(), crate::error::QuatError>(())
    });

    match result {
        Ok(Ok(())) => 0,
        _ => -1,
    }
}

// ==========================================
// 3. Masovni pristup memoriji za NumPy / C++
// ==========================================

/// Vraća pokazivač na unutrašnji bafer i njegovu dužinu u bajtovima.
/// Spoljni jezik može direktno da čita memoriju bez kopiranja (Zero-Copy).
#[unsafe(no_mangle)]
pub extern "C" fn quat_vec_get_data_buffer(
    ptr: *const QuatVec, 
    out_data: *mut *const c_uchar, 
    out_size: *mut usize
) -> c_int {
    if ptr.is_null() || out_data.is_null() || out_size.is_null() {
        return -1;
    }
    unsafe {
        let vec = &*ptr;
        let raw = vec.raw_data();
        *out_data = raw.as_ptr();
        *out_size = raw.len();
    }
    0
}

/// Retrieves a single quaternary value (`0..=3`) at `index` into `out_val`.
/// Returns `0` on success, `-1` on null pointer, out-of-bounds, or panic.
#[unsafe(no_mangle)]
pub extern "C" fn quat_vec_get(
    ptr: *const QuatVec,
    index: usize,
    out_val: *mut c_uchar,
) -> c_int {
    if ptr.is_null() || out_val.is_null() {
        return -1;
    }
    let res = catch_unwind(|| {
        // Safety: `ptr` and `out_val` are non-null pointers checked above.
        let vec = unsafe { &*ptr };
        match vec.get(index) {
            Ok(q) => {
                unsafe { *out_val = q.value() as c_uchar };
                0
            }
            Err(_) => -1,
        }
    });
    res.unwrap_or(-1)
}

/// Sets a single quaternary value (`0..=3`) at `index`.
/// Returns `0` on success, `-1` on invalid value, out-of-bounds, null pointer, or panic.
#[unsafe(no_mangle)]
pub extern "C" fn quat_vec_set(
    ptr: *mut QuatVec,
    index: usize,
    val: c_uchar,
) -> c_int {
    if ptr.is_null() {
        return -1;
    }
    let res = catch_unwind(|| {
        // Safety: `ptr` is non-null and uniquely accessed within the closure.
        let vec = unsafe { &mut *ptr };
        let q = match Quat::new(val as u8) {
            Ok(q) => q,
            Err(_) => return -1,
        };
        match vec.set(index, q) {
            Ok(()) => 0,
            Err(_) => -1,
        }
    });
    res.unwrap_or(-1)
}

/// Applies runtime-dispatched bulk Post negation (`3 - x`) across packed byte buffers.
/// Returns `0` on success, `-1` on null pointers, length mismatch, or panic.
#[unsafe(no_mangle)]
pub extern "C" fn quat_bulk_post_neg(
    input_ptr: *const c_uchar,
    output_ptr: *mut c_uchar,
    byte_len: usize,
) -> c_int {
    if input_ptr.is_null() || output_ptr.is_null() {
        return -1;
    }
    let res = catch_unwind(|| {
        // Safety: pointers are non-null; caller guarantees valid buffers of at least `byte_len` bytes.
        let input = unsafe { std::slice::from_raw_parts(input_ptr as *const u8, byte_len) };
        let output = unsafe { std::slice::from_raw_parts_mut(output_ptr as *mut u8, byte_len) };
        crate::simd::bulk_post_neg_auto(input, output);
        0
    });
    res.unwrap_or(-1)
}

// ============================================================================
// Optional Python bindings (enable with `--features python` and `pyo3` dependency)
// ============================================================================
#[cfg(feature = "python")]
mod python_bindings {
    use super::*;
    use pyo3::exceptions::{PyIndexError, PyValueError};
    use pyo3::prelude::*;

    #[pyclass(name = "QuatVec")]
    pub struct PyQuatVec {
        inner: QuatVec,
    }

    #[pymethods]
    impl PyQuatVec {
        #[new]
        pub fn new() -> Self {
            Self {
                inner: QuatVec::new(),
            }
        }

        pub fn push(&mut self, val: u8) -> PyResult<()> {
            let q = Quat::new(val).map_err(|e| PyValueError::new_err(e.to_string()))?;
            self.inner.push(q);
            Ok(())
        }

        pub fn get(&self, index: usize) -> PyResult<u8> {
            self.inner
                .get(index)
                .map(|q| q.value())
                .map_err(|e| PyIndexError::new_err(e.to_string()))
        }

        pub fn set(&mut self, index: usize, val: u8) -> PyResult<()> {
            let q = Quat::new(val).map_err(|e| PyValueError::new_err(e.to_string()))?;
            self.inner
                .set(index, q)
                .map_err(|e| PyIndexError::new_err(e.to_string()))
        }

        pub fn __len__(&self) -> usize {
            self.inner.len()
        }
    }

    #[pymodule]
    pub fn quat_math(m: &Bound<'_, PyModule>) -> PyResult<()> {
        m.add_class::<PyQuatVec>()?;
        Ok(())
    }
}