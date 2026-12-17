//! mem_r.c (qhull 2020.2): the memory manager's size table, which decides the `maxsize` qset_r.c's `qh_setnew` gives
//! a set (a short allocation is rounded up to the next size of the table). The free lists and buffers themselves
//! only reuse memory; in Rust a set owns its storage, so they are not modelled. `qh_errexit` is a panic with qhull's
//! message.

/// `qhmemT` (mem_r.h), the fields the size table and the set functions read.
#[derive(Clone, Debug, Default)]
#[allow(non_snake_case)]
pub struct QhMemT {
    /// `BUFsize`: size of memory allocation buffer
    pub BUFsize: i32,
    /// `BUFinit`: initial memory allocation buffer
    pub BUFinit: i32,
    /// `TABLEsize`: actual number of sizes in free list table
    pub TABLEsize: i32,
    /// `NUMsizes`: maximum number of sizes in free list table
    pub NUMsizes: i32,
    /// `LASTsize`: last size in free list table
    pub LASTsize: i32,
    /// `ALIGNmask`: worst-case alignment, must be 2^n-1
    pub ALIGNmask: i32,
    /// `indextable`: size -> index of the free list (LASTsize + 1 entries)
    pub indextable: Vec<i32>,
    /// `sizetable`: size of each free list (NUMsizes entries)
    pub sizetable: Vec<i32>,
    /// `IStracing`
    pub IStracing: i32,
    /// `tempstack`: the stack of temporary sets (qset_r.c `qh_settemp`), as a set of set ids
    pub tempstack: Option<crate::qset_r::SetT>,
    /// `cntlarger`: count of setlarger's
    pub cntlarger: i32,
    /// `totlarger`: total copied by setlarger
    pub totlarger: i32,
    /// The next set id (a set's address in C: what other sets hold and compare); 0 is NULL.
    pub next_set_id: usize,
}

/// `qh_meminit(qh, ferr)` (mem_r.c 304-323): a zeroed memory manager.
pub fn qh_meminit() -> QhMemT {
    QhMemT { next_set_id: 1, ..Default::default() }
}

/// `qh_meminitbuffers(qh, tracelevel, alignment, numsizes, bufsize, bufinit)` (mem_r.c 333-350).
pub fn qh_meminitbuffers(qhmem: &mut QhMemT, tracelevel: i32, alignment: i32, numsizes: i32, bufsize: i32, bufinit: i32) {
    qhmem.IStracing = tracelevel;
    qhmem.NUMsizes = numsizes;
    qhmem.BUFsize = bufsize;
    qhmem.BUFinit = bufinit;
    qhmem.ALIGNmask = alignment - 1;
    if qhmem.ALIGNmask & !qhmem.ALIGNmask != 0 {
        panic!("qhull internal error (qh_meminit): memory alignment {alignment} is not a power of 2");
    }
    // calloc((size_t)numsizes, sizeof(int)); the free lists are not modelled
    qhmem.sizetable = vec![0; numsizes.max(0) as usize];
}

/// `qh_intcompare(i, j)` (mem_r.c 54-63): `*((const int *)i) - *((const int *)j)`.
fn qh_intcompare(i: &i32, j: &i32) -> std::cmp::Ordering {
    i.wrapping_sub(*j).cmp(&0)
}

/// `qh_memsetup(qh)` (mem_r.c 360-385): sorts the size table and builds the index table.
pub fn qh_memsetup(qhmem: &mut QhMemT) {
    // qsort(qh->qhmem.sizetable, (size_t)qh->qhmem.TABLEsize, sizeof(int), qh_intcompare): the sizes are distinct
    // (qh_memsize), so any sort gives qsort's order
    let n = qhmem.TABLEsize as usize;
    qhmem.sizetable[..n].sort_by(qh_intcompare);
    qhmem.LASTsize = qhmem.sizetable[n - 1];
    if qhmem.LASTsize >= qhmem.BUFsize || qhmem.LASTsize >= qhmem.BUFinit {
        panic!(
            "qhull error (qh_memsetup): largest mem size {} is >= buffer size {} or initial buffer size {}",
            qhmem.LASTsize, qhmem.BUFsize, qhmem.BUFinit
        );
    }
    let last = qhmem.LASTsize as usize;
    qhmem.indextable = (0..=last as i32).collect();
    let mut i = 0usize;
    for k in 0..=last {
        if qhmem.indextable[k] <= qhmem.sizetable[i] {
            qhmem.indextable[k] = i as i32;
        } else {
            i += 1;
            qhmem.indextable[k] = i as i32;
        }
    }
}

/// `qh_memsize(qh, size)` (mem_r.c 391-412): adds a size, rounded up to the alignment, to the size table.
pub fn qh_memsize(qhmem: &mut QhMemT, size: i32) {
    if qhmem.LASTsize != 0 {
        panic!("qhull error (qh_memsize): called after qhmem_setup");
    }
    let size = (size + qhmem.ALIGNmask) & !qhmem.ALIGNmask;
    for k in (0..qhmem.TABLEsize as usize).rev() {
        if qhmem.sizetable[k] == size {
            return;
        }
    }
    if qhmem.TABLEsize < qhmem.NUMsizes {
        qhmem.sizetable[qhmem.TABLEsize as usize] = size;
        qhmem.TABLEsize += 1;
    } else {
        // qh_fprintf 7060: "qhull warning (memsize): free list table has room for only %d sizes"
        eprintln!("qhull warning (memsize): free list table has room for only {} sizes", qhmem.NUMsizes);
    }
}
