# Quat Math (`quat_math`)

`quat_math` is a high-performance, memory-efficient Rust library designed for quaternary logic and arithmetic (base-4). By packing 4 quaternary digits (each taking 2 bits) into a single standard byte (`u8`), it achieves an optimal **4-to-1 byte packing ratio**[cite: 5, 7], making it ideal for memory-constrained environments and high-speed vectorized operations.

---

## Features

* **`Quat`**: Represents a single quaternary digit (quat) packed into 2 bits, with values ranging from `0` to `3` (binary: `00`, `01`, `10`, `11`)[cite: 2].
* **Arithmetic Operations**: Implements `Add`, `Sub`, and `Mul` utilizing modulo 4 arithmetic and Euclidean remainder (`rem_euclid`)[cite: 1].
* **Logic Operations**: Custom bitwise and logical implementations for `NOT`, `BitAnd`, `BitOr`, and `BitXor`[cite: 4].
* **`QuatWord`**: Packs 4 quaternary digits into a single standard `u8` following the layout `[Q3: 7..6 | Q2: 5..4 | Q1: 3..2 | Q0: 1..0]`[cite: 5].
* **`QuatVec`**: A high-performance dynamic vector storing quaternary values with automatic memory management, bounds checking, and zero-copy raw buffer access[cite: 7, 8].
* **FFI Support**: Production-ready C-compatible FFI layer with panic safety (`catch_unwind`) and bulk processing capabilities.
* **Advanced Quaternary Algebra**: Comprehensive multi-valued logic operations including Post cyclic shift, Post negation, Łukasiewicz implication, and Min/Max operators.
* **SIMD & Bulk Vectorization**: High-performance batch processing capabilities utilizing 64-bit CPU registers for rapid data manipulation.
* **Advanced Implication Systems**: Extended many-valued logic support including Gödel, Goguen (Product), and Kleene-Dienes implications.
* **T-Norms & T-Conorms**: Comprehensive fuzzy logic operators such as Minimum, Product, and Łukasiewicz T-norms/S-norms.
* **Modal Operators**: Built-in Necessity (Box) and Possibility (Diamond) operators for quaternary logic states.
* **AVX2 Hardware Acceleration**: High-performance vectorized bulk operations utilizing x86_64 AVX2 CPU registers.
* **Post Algebra & PDNF Synthesis**: Functional completeness operators (`join`, `meet`, `cyclic_next`, `cyclic_prev`, `post_not`, `characteristic`) and unary/binary Post Disjunctive Normal Form (`eval_unary_pdnf`, `eval_binary_pdnf`) evaluation.
* **Zero-Copy Views & Slices**: Lightweight non-owning slice and view types (`QuatSlice`, `QuatView`, `QuatMutView`) for safe inspection and mutation over packed quaternary buffers without copying.
* **Quaternary Matrices (`QuatMatrix`)**: Row-major 2D quaternary matrices supporting indexing, transposition (`transpose`), and Post Max-Min matrix multiplication (`matmul_post`).
* **Runtime SIMD Dispatch**: Automatic runtime feature detection (`bulk_post_neg_auto`, `bulk_min_auto`) selecting AVX2 when available with a clean scalar fallback.

---

## Benchmark

| Test / Benchmark Suite | Workload | Total Time | Avg. per Iteration |
| :--- | :--- | :--- | :--- |
| `test_ffi_quat_vector_lifecycle` | 5,000 iter | 2.4246 ms | ~0.4849 µs |
| `test_ffi_quat_arithmetic` | 50,000 iter | 2.8986 ms | ~0.0580 µs |
| `test_quat_constants` | 100,000 iter | 2.8434 ms | ~0.0284 µs |
| `test_quat_creation_and_validation` | 50,000 iter | 3.7681 ms | ~0.0754 µs |
| `test_quat_vec_operations` | 10,000 iter | 3.4657 ms | ~0.3466 µs |
| `test_quat_bitwise_logic` | 50,000 iter | 5.296 ms | ~0.1059 µs |
| `test_quat_modular_arithmetic` | 50,000 iter | 5.5979 ms | ~0.1120 µs |
| `test_quat_vec_from_iterator` | 10,000 iter | 7.7212 ms | ~0.7721 µs |
| `test_quaternary_algebra` | 50,000 iter | 6.9862 ms | ~0.1397 µs |
| `test_quat_word_packing` | 50,000 iter | 8.1716 ms | ~0.1634 µs |
| `test_new_algebra_features` | 50,000 iter | 13.9333 ms | ~0.2787 µs |
| `test_stress_quat_vec_large_scale` | 100 iter × 1k elems | 10.1528 ms | ~101.5280 µs |
| `test_simd_bulk_operations` | 50,000 iter | 15.2718 ms | ~0.3054 µs |
| `test_zero_copy_views_and_vector_ops` | 10,000 iter | 15.66 ms | ~1.5660 µs |
| `test_runtime_simd_dispatch_and_extended_ffi` | 10,000 iter | 24.195 ms | ~2.4195 µs |
| `test_inline_performance_benchmark` | 10,000 iter | 50.1465 ms | ~5.0147 µs |
| `test_quat_matrix_operations` | 10,000 iter | 50.8546 ms | ~5.0855 µs |
| `test_post_algebra_and_pdnf` | 50,000 iter | 60.9049 ms | ~1.2181 µs |

---

## Licensing

This project is dual-licensed:

* **Open Source (AGPLv3):** Free to use for open-source projects. If you use or modify this library in your software or network service, your source code must also be open-source under AGPLv3.
* **Commercial License:** Required if you want to use `quat_math` in closed-source or proprietary commercial software without AGPLv3 restrictions.

For commercial licensing, contact: **strahinjastojanovic826@gmail.com**

---

## Installation

Add this to your `Cargo.toml`:

```toml
[dependencies]
quat_math = "0.6.0"
```

To build as a shared library for FFI consumers (C, C++, Python, etc.), configure the library type:

```toml
[lib]
name = "quat_math"
crate-type = ["cdylib", "rlib"]
```

---

## Quick Start Guide

### Basic Quat Arithmetic
```rust
use quat_math::quat::Quat;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let q1 = Quat::ONE; // binary 01
    let q2 = Quat::TWO; // binary 10

    // Modular addition (1 + 2 = 3)
    let sum = q1 + q2;
    assert_eq!(sum.value(), 3);

    Ok(())
}
```

### Using Packed Vectors (`QuatVec`)
```rust
use quat_math::vector::QuatVec;
use quat_math::quat::Quat;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut vec = QuatVec::new();
    
    // Push quats safely into the vector
    vec.push(Quat::ZERO)?;
    vec.push(Quat::THREE)?;

    // Access raw 4-to-1 packed byte buffer via zero-copy
    let raw_bytes: &[u8] = vec.raw_data();
    println!("Packed data buffer length: {} bytes", raw_bytes.len());

    Ok(())
}
```

### Advanced Fuzzy Logic & Modal Operations
```rust
use quat_math::quat::Quat;
use quat_math::algebra::*;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let q1 = Quat::ONE;     // 1
    let q2 = Quat::TWO;     // 2
    let q3 = Quat::THREE;   // 3

    // Gödel Implication
    let godel = q1.godel_impl(q2);
    assert_eq!(godel.value(), 3);

    // Łukasiewicz T-Norm & S-Norm
    let t_norm = q1.t_norm_lukasiewicz(q2);
    let s_norm = q1.s_norm_lukasiewicz(q2);
    assert_eq!(t_norm.value(), 0);
    assert_eq!(s_norm.value(), 3);

    // Modal Operators (Necessity / Box)
    let box_q = q3.necessity();
    assert_eq!(box_q.value(), 3);

    Ok(())
}
```

### Post Algebra Completeness & PDNF Synthesis

```rust
use quat_math::algebra::{eval_binary_pdnf, eval_unary_pdnf, PostAlgebra};
use quat_math::packed::QuatWord;
use quat_math::quat::Quat;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let x = Quat::ONE;
    let y = Quat::THREE;

    // Functional completeness operators on Quat
    let joined = x.join(y);
    let met = x.meet(y);
    let next_q = x.cyclic_next();
    let prev_q = x.cyclic_prev();
    let inv_q = x.post_not();
    let lit = x.characteristic(1);

    assert_eq!(joined, Quat::THREE);
    assert_eq!(met, Quat::ONE);
    assert_eq!(next_q, Quat::TWO);
    assert_eq!(prev_q, Quat::ZERO);
    assert_eq!(inv_q, Quat::TWO);
    assert_eq!(lit, Quat::THREE);

    // Evaluate arbitrary unary function via Post Disjunctive Normal Form (PDNF)
    let unary_table = [Quat::TWO, Quat::ZERO, Quat::THREE, Quat::ONE];
    assert_eq!(eval_unary_pdnf(Quat::TWO, unary_table), Quat::THREE);

    // Evaluate arbitrary binary function via 2-variable PDNF
    let binary_table = [
        [Quat::ZERO, Quat::ONE, Quat::TWO, Quat::THREE],
        [Quat::ONE, Quat::ONE, Quat::TWO, Quat::THREE],
        [Quat::TWO, Quat::TWO, Quat::TWO, Quat::THREE],
        [Quat::THREE, Quat::THREE, Quat::THREE, Quat::THREE],
    ];
    assert_eq!(eval_binary_pdnf(Quat::ONE, Quat::TWO, binary_table), Quat::TWO);

    // Parallel Post negation across 4 packed quats in a QuatWord
    let word = QuatWord::new(Quat::ZERO, Quat::ONE, Quat::TWO, Quat::THREE);
    let neg_word = word.parallel_post_not();
    assert_eq!(neg_word.get(0)?, Quat::THREE);

    Ok(())
}
```

### Zero-Copy Views & Quaternary Matrices

```rust
use quat_math::matrix::QuatMatrix;
use quat_math::quat::Quat;
use quat_math::simd::bulk_post_neg_auto;
use quat_math::vector::{QuatMutView, QuatSlice, QuatView, QuatVec};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // 1. Vector with explicit quat count and zero-copy views
    let mut vec = QuatVec::full(Quat::TWO, 5);
    let slice: QuatSlice<'_> = vec.as_slice();
    let view: QuatView<'_> = vec.as_view();
    assert_eq!(slice.len(), 5);
    assert_eq!(view.get(0)?, Quat::TWO);

    {
        let mut mut_view: QuatMutView<'_> = vec.as_mut_view();
        mut_view.set(1, Quat::ZERO)?;
    }
    assert_eq!(vec.get(1)?, Quat::ZERO);

    // 2. Runtime-dispatched bulk Post negation
    let raw_in = vec![0b11_10_01_00u8; 8];
    let mut raw_out = vec![0u8; 8];
    bulk_post_neg_auto(&raw_in, &mut raw_out);
    assert_eq!(raw_out[0], 0b00_01_10_11);

    // 3. Matrix operations (transpose & Post Max-Min multiplication)
    let mut a = QuatMatrix::zeros(2, 2);
    a.set(0, 0, Quat::ONE)?;
    a.set(0, 1, Quat::THREE)?;
    a.set(1, 0, Quat::TWO)?;
    a.set(1, 1, Quat::ONE)?;

    let mut b = QuatMatrix::zeros(2, 2);
    b.set(0, 0, Quat::TWO)?;
    b.set(0, 1, Quat::ONE)?;
    b.set(1, 0, Quat::THREE)?;
    b.set(1, 1, Quat::TWO)?;

    let c = a.matmul_post(&b)?;
    let at = a.transpose();
    assert_eq!(c.get(0, 1)?, Quat::TWO);
    assert_eq!(at.get(1, 0)?, Quat::THREE);

    Ok(())
}
```

### Advanced Algebra & SIMD Operations
```rust
use quat_math::quat::Quat;
use quat_math::algebra::*;
use quat_math::simd::QuatSimd;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let q1 = Quat::ONE; // binary 01
    
    // Post Cyclic Shift: (x + 1) mod 4
    let cycled = q1.cycle();
    assert_eq!(cycled.value(), 2);

    // Post Inversion (Diametrical Negation): 3 - x
    let neg = q1.post_neg();
    assert_eq!(neg.value(), 2);

    // SIMD Bulk Post Negation on raw bytes
    let input = vec![0b11100100u8; 4]; // 16 quats packed
    let mut output = vec![0u8; 4];
    QuatSimd::bulk_post_neg(&input, &mut output);

    Ok(())
}
```

# FFI Import Examples for `quat_math`

Here are code examples demonstrating how to import and use your compiled `quat_math` shared library (`.dll`, `.so`, or `.dylib`) in other popular programming languages using the C-compatible FFI interface.

---

## 1. Python (Using `ctypes` and NumPy)

Python can load the compiled shared library and map the zero-copy raw memory buffer directly into a NumPy array, allowing high-speed vectorized operations.

```python
import ctypes
import numpy as np

# Load the shared library (e.g., quat_math.dll on Windows, libquat_math.so on Linux)
lib = ctypes.CDLL("./libquat_math.so")

# Define argument and return types for safety
lib.quat_vec_new.restype = ctypes.c_void_p
lib.quat_vec_free.argtypes = [ctypes.c_void_p]
lib.quat_vec_len.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_size_t)]
lib.quat_vec_push_bulk.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_ubyte), ctypes.c_size_t]
lib.quat_vec_get.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.POINTER(ctypes.c_ubyte)]
lib.quat_vec_set.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_ubyte]
lib.quat_vec_get_data_buffer.argtypes = [
    ctypes.c_void_p,
    ctypes.POINTER(ctypes.c_void_p),
    ctypes.POINTER(ctypes.c_size_t),
]
lib.quat_bulk_post_neg.argtypes = [
    ctypes.POINTER(ctypes.c_ubyte),
    ctypes.POINTER(ctypes.c_ubyte),
    ctypes.c_size_t,
]

# 1. Create a new QuatVec instance
vec_ptr = lib.quat_vec_new()

# 2. Push bulk data (quaternary values ranging from 0 to 3)
data = (ctypes.c_ubyte * 4)(0, 1, 2, 3)
lib.quat_vec_push_bulk(vec_ptr, data, 4)

# 3. Read and update individual elements
val = ctypes.c_ubyte()
if lib.quat_vec_get(vec_ptr, 1, ctypes.byref(val)) == 0:
    print("Quat at index 1:", val.value)

lib.quat_vec_set(vec_ptr, 1, 3)
if lib.quat_vec_get(vec_ptr, 1, ctypes.byref(val)) == 0:
    print("Updated quat at index 1:", val.value)

# 4. Access the raw 4-to-1 packed buffer via zero-copy
buf_ptr = ctypes.c_void_p()
buf_size = ctypes.c_size_t()
lib.quat_vec_get_data_buffer(vec_ptr, ctypes.byref(buf_ptr), ctypes.byref(buf_size))

raw_array = np.frombuffer(
    (ctypes.c_ubyte * buf_size.value).from_address(buf_ptr.value),
    dtype=np.uint8,
)
print("Packed raw buffer in Python (NumPy):", raw_array)

# 5. Bulk Post negation (3 - x) over packed bytes
neg_out = (ctypes.c_ubyte * len(raw_array))()
lib.quat_bulk_post_neg(
    raw_array.ctypes.data_as(ctypes.POINTER(ctypes.c_ubyte)),
    neg_out,
    len(raw_array),
)
print("Bulk post-negated byte:", neg_out[0])

# 6. Clean up allocated memory
lib.quat_vec_free(vec_ptr)
```

---

## 2. C / C++ (Native FFI Integration)

Using the library natively in C or C++ by linking against the shared library and calling the exported `extern "C"` functions.

```c
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>

// Forward declarations of FFI functions
void* quat_vec_new(void);
void quat_vec_free(void* ptr);
int quat_vec_len(const void* ptr, size_t* out_len);
int quat_vec_push_bulk(void* ptr, const uint8_t* data, size_t len);
int quat_vec_get(const void* ptr, size_t index, unsigned char* out_val);
int quat_vec_set(void* ptr, size_t index, unsigned char val);
int quat_vec_get_data_buffer(const void* ptr, const uint8_t** out_data, size_t* out_size);
int quat_bulk_post_neg(const unsigned char* input_ptr, unsigned char* output_ptr, size_t byte_len);

int main(void) {
    // 1. Initialize vector
    void* vec = quat_vec_new();
    if (!vec) {
        fprintf(stderr, "Failed to create QuatVec\n");
        return 1;
    }

    // 2. Push elements in bulk
    uint8_t values[4] = {0, 1, 2, 3};
    quat_vec_push_bulk(vec, values, 4);

    // 3. Read and modify elements
    unsigned char qval = 0;
    if (quat_vec_get(vec, 2, &qval) == 0) {
        printf("Quat[2] = %u\n", (unsigned)qval);
    }
    quat_vec_set(vec, 2, 0);
    if (quat_vec_get(vec, 2, &qval) == 0) {
        printf("Updated Quat[2] = %u\n", (unsigned)qval);
    }

    // 4. Get zero-copy buffer pointer and run bulk Post negation
    const uint8_t* buffer = NULL;
    size_t size = 0;
    if (quat_vec_get_data_buffer(vec, &buffer, &size) == 0 && size > 0) {
        printf("Packed buffer size in bytes: %zu\n", size);
        printf("First packed byte: 0x%02X\n", buffer[0]);

        unsigned char neg_out = 0;
        if (quat_bulk_post_neg(buffer, &neg_out, 1) == 0) {
            printf("Post-negated first byte: 0x%02X\n", (unsigned)neg_out);
        }
    }

    // 5. Free memory
    quat_vec_free(vec);
    return 0;
}
```

---

## 3. C# (.NET / Unity via P/Invoke)

Importing and calling the library inside C# applications or Unity games using Platform Invoke (`DllImport`).

```csharp
using System;
using System.Runtime.InteropServices;

class Program
{
    const string LibraryName = "quat_math";

    [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
    public static extern IntPtr quat_vec_new();

    [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
    public static extern void quat_vec_free(IntPtr ptr);

    [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
    public static extern int quat_vec_len(IntPtr ptr, out UIntPtr outLen);

    [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
    public static extern int quat_vec_push_bulk(IntPtr ptr, byte[] data, UIntPtr len);

    [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
    public static extern int quat_vec_get(IntPtr ptr, UIntPtr index, out byte outVal);

    [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
    public static extern int quat_vec_set(IntPtr ptr, UIntPtr index, byte val);

    [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
    public static extern int quat_vec_get_data_buffer(IntPtr ptr, out IntPtr outData, out UIntPtr outSize);

    [DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
    public static extern int quat_bulk_post_neg(byte[] inputPtr, [Out] byte[] outputPtr, UIntPtr byteLen);

    static void Main()
    {
        // 1. Create vector
        IntPtr vecPtr = quat_vec_new();
        if (vecPtr != IntPtr.Zero)
        {
            // 2. Push data array
            byte[] values = new byte[] { 0, 1, 2, 3 };
            quat_vec_push_bulk(vecPtr, values, (UIntPtr)values.Length);

            // 3. Get and set individual elements
            byte qval;
            if (quat_vec_get(vecPtr, (UIntPtr)1, out qval) == 0)
            {
                Console.WriteLine($"Quat[1] = {qval}");
            }
            quat_vec_set(vecPtr, (UIntPtr)1, 3);

            // 4. Bulk Post negation over packed bytes
            byte[] negOut = new byte[1];
            quat_bulk_post_neg(new byte[] { 0b11_10_01_00 }, negOut, (UIntPtr)1);
            Console.WriteLine($"Bulk post-negated byte: {negOut[0]}");

            Console.WriteLine("Successfully ran QuatVec operations via C# P/Invoke.");

            // 5. Free resources
            quat_vec_free(vecPtr);
        }
    }
}
```