//! qset_r.c (qhull 2020.2): qhull's sets. A `setT` is `maxsize` element slots and one more slot, `e[maxsize]`,
//! holding the actual size + 1, or 0 when the set is full; the elements are followed by a NULL. Elements are
//! pointers in C (facets, vertices, ridges, other sets); here they are `usize` handles, 0 being NULL, compared as
//! the C pointers are (`qh_setaddsorted` orders by value). A set's own address is its `id` (`QhMemT::next_set_id`),
//! which is what the temporary stack holds. The storage is `e: Vec<usize>` of `maxsize + 1` words, so a write of
//! the NULL terminator into `e[maxsize]` reads back as size 0 (full), as the C union does. `qh_errexit` is a panic
//! with qhull's message. Line numbers are qhull 2020.2's.
use crate::mem_r::QhMemT;

/// `sizeof(setT)` on a 64-bit build: `int maxsize` (padded) and the first element slot.
pub const SIZEOF_SET_T: i32 = 16;
/// `SETelemsize`: `(int)sizeof(setelemT)`.
pub const SETELEMSIZE: i32 = 8;

/// `setT` (qset_r.h).
#[derive(Clone, Debug, PartialEq)]
pub struct SetT {
    /// The set's address.
    pub id: usize,
    /// `maxsize`: maximum number of elements (except NULL)
    pub maxsize: i32,
    /// `e[maxsize + 1]`: the elements, then the size slot (`e[maxsize].i`).
    pub e: Vec<usize>,
}

impl SetT {
    /// `SETsizeaddr_(set)->i`
    #[inline]
    fn size_slot(&self) -> i32 {
        self.e[self.maxsize as usize] as i32
    }
    #[inline]
    fn set_size_slot(&mut self, i: i32) {
        let m = self.maxsize as usize;
        self.e[m] = i as usize;
    }
    /// `SETreturnsize_(set, size)`
    #[inline]
    pub fn returnsize(&self) -> i32 {
        let s = self.size_slot();
        if s != 0 {
            s - 1
        } else {
            self.maxsize
        }
    }
    /// The elements before the NULL terminator (`FOREACHelem_`).
    pub fn elements(&self) -> Vec<usize> {
        self.e.iter().take_while(|&&x| x != 0).copied().collect()
    }
}

/// `qh_setaddnth(qh, setp, nth, newelem)` (qset_r.c 63-84): adds newelem as the nth element of the sorted or
/// unsorted *setp.
pub fn qh_setaddnth(qhmem: &mut QhMemT, setp: &mut Option<SetT>, nth: i32, newelem: usize) {
    if setp.as_ref().map_or(true, |s| s.size_slot() == 0) {
        qh_setlarger(qhmem, setp);
    }
    let set = setp.as_mut().expect("set");
    let oldsize = set.size_slot() - 1;
    if nth < 0 || nth > oldsize {
        panic!("qhull internal error (qh_setaddnth): nth {nth} is out-of-bounds for set:");
    }
    let m = set.maxsize as usize;
    set.e[m] = set.e[m].wrapping_add(1); // sizep->i++
    // for (i=oldsize-nth+1; i--; ) (newp--)->p= (oldp--)->p;   /* move at least NULL, may overwrite *sizep */
    let mut oldp = oldsize as usize;
    let mut newp = oldp + 1;
    for _ in 0..(oldsize - nth + 1) {
        set.e[newp] = set.e[oldp];
        newp = newp.wrapping_sub(1);
        oldp = oldp.wrapping_sub(1);
    }
    set.e[newp] = newelem;
}

/// `qh_setaddsorted(qh, setp, newelem)` (qset_r.c 102-115): adds newelem into the sorted *setp; nop if present.
pub fn qh_setaddsorted(qhmem: &mut QhMemT, setp: &mut Option<SetT>, newelem: usize) {
    let mut newindex = 0;
    if let Some(set) = setp.as_ref() {
        for elem in set.elements() {
            if elem < newelem {
                newindex += 1;
            } else if elem == newelem {
                return;
            } else {
                break;
            }
        }
    }
    qh_setaddnth(qhmem, setp, newindex, newelem);
}

/// `qh_setappend(qh, setp, newelem)` (qset_r.c 133-149): appends newelem to *setp (nop for NULL).
pub fn qh_setappend(qhmem: &mut QhMemT, setp: &mut Option<SetT>, newelem: usize) {
    if newelem == 0 {
        return;
    }
    if setp.as_ref().map_or(true, |s| s.size_slot() == 0) {
        qh_setlarger(qhmem, setp);
    }
    let set = setp.as_mut().expect("set");
    let count = set.size_slot() - 1;
    set.set_size_slot(count + 2); // count= (sizep->i)++ - 1;
    let endp = count as usize;
    set.e[endp] = newelem;
    set.e[endp + 1] = 0; // may overwrite *sizep (full)
}

/// `qh_setappend_set(qh, setp, setA)` (qset_r.c 165-193): appends setA to *setp.
pub fn qh_setappend_set(qhmem: &mut QhMemT, setp: &mut Option<SetT>, set_a: Option<&SetT>) {
    let Some(set_a) = set_a else { return };
    let size_a = set_a.returnsize();
    if setp.is_none() {
        *setp = Some(qh_setnew(qhmem, size_a));
    }
    let mut size = setp.as_ref().expect("set").size_slot();
    if size == 0 {
        size = setp.as_ref().expect("set").maxsize;
    } else {
        size -= 1;
    }
    if size + size_a > setp.as_ref().expect("set").maxsize {
        let mut oldset = setp.take();
        *setp = Some(qh_setcopy(qhmem, oldset.as_ref().expect("set"), size_a));
        qh_setfree(qhmem, &mut oldset);
    }
    if size_a > 0 {
        let set = setp.as_mut().expect("set");
        set.set_size_slot(size + size_a + 1); // memcpy may overwrite
        // memcpy(&(*setp)->e[size].p, &setA->e[0].p, (sizeA+1) * SETelemsize)
        for k in 0..=(size_a as usize) {
            set.e[size as usize + k] = set_a.e[k];
        }
    }
}

/// `qh_setappend2ndlast(qh, setp, newelem)` (qset_r.c 209-222): makes newelem the next to the last element.
pub fn qh_setappend2ndlast(qhmem: &mut QhMemT, setp: &mut Option<SetT>, newelem: usize) {
    if setp.as_ref().map_or(true, |s| s.size_slot() == 0) {
        qh_setlarger(qhmem, setp);
    }
    let set = setp.as_mut().expect("set");
    let count = set.size_slot() - 1;
    set.set_size_slot(count + 2);
    let endp = count as usize; // NULL
    let lastp = endp.wrapping_sub(1);
    set.e[endp] = set.e[lastp];
    set.e[endp + 1] = 0; // may overwrite *sizep
    set.e[lastp] = newelem;
}

/// `qh_setcopy(qh, set, extra)` (qset_r.c 312-323): a copy of set with room for `extra` more elements.
pub fn qh_setcopy(qhmem: &mut QhMemT, set: &SetT, extra: i32) -> SetT {
    let extra = extra.max(0);
    let size = set.returnsize();
    let mut newset = qh_setnew(qhmem, size + extra);
    newset.set_size_slot(size + 1); // memcpy may overwrite
    for k in 0..=(size as usize) {
        newset.e[k] = set.e[k];
    }
    newset
}

/// `qh_setdel(set, oldelem)` (qset_r.c 346-366): deletes oldelem from an unsorted set (the last element takes its
/// place); returns it, or NULL.
pub fn qh_setdel(set: Option<&mut SetT>, oldelem: usize) -> usize {
    let Some(set) = set else { return 0 };
    let mut elemp = 0usize;
    while set.e[elemp] != oldelem && set.e[elemp] != 0 {
        elemp += 1;
    }
    if set.e[elemp] != 0 {
        let s = set.size_slot();
        set.set_size_slot(s - 1);
        if s == 0 {
            // if was a full set
            let m = set.maxsize;
            set.set_size_slot(m);
        }
        let lastp = (set.size_slot() - 1) as usize;
        set.e[elemp] = set.e[lastp]; // may overwrite itself
        set.e[lastp] = 0;
        return oldelem;
    }
    0
}

/// `qh_setdellast(set)` (qset_r.c 386-406): deletes and returns the last element, or NULL.
pub fn qh_setdellast(set: Option<&mut SetT>) -> usize {
    let Some(set) = set else { return 0 };
    if set.e[0] == 0 {
        return 0;
    }
    let setsize = set.size_slot();
    if setsize != 0 {
        let k = (setsize - 2) as usize;
        let returnvalue = set.e[k];
        set.e[k] = 0;
        set.set_size_slot(setsize - 1);
        returnvalue
    } else {
        let maxsize = set.maxsize;
        let k = (maxsize - 1) as usize;
        let returnvalue = set.e[k];
        set.e[k] = 0;
        set.set_size_slot(maxsize);
        returnvalue
    }
}

/// `qh_setdelnth(qh, set, nth)` (qset_r.c 426-445): deletes the nth element of an unsorted set (the last element
/// takes its place) and returns it.
pub fn qh_setdelnth(set: &mut SetT, nth: i32) -> usize {
    let s = set.size_slot();
    set.set_size_slot(s - 1);
    if s == 0 {
        let m = set.maxsize;
        set.set_size_slot(m);
    }
    if nth < 0 || nth >= set.size_slot() {
        panic!("qhull internal error (qh_setdelnth): nth {nth} is out-of-bounds for set:");
    }
    let elemp = nth as usize;
    let lastp = (set.size_slot() - 1) as usize;
    let elem = set.e[elemp];
    set.e[elemp] = set.e[lastp]; // may overwrite itself
    set.e[lastp] = 0;
    elem
}

/// `qh_setdelnthsorted(qh, set, nth)` (qset_r.c 467-485): deletes the nth element of a sorted set (the rest move
/// down) and returns it.
pub fn qh_setdelnthsorted(set: &mut SetT, nth: i32) -> usize {
    let s = set.size_slot();
    if nth < 0 || (s != 0 && nth >= s - 1) || nth >= set.maxsize {
        panic!("qhull internal error (qh_setdelnthsorted): nth {nth} is out-of-bounds for set:");
    }
    let mut newp = nth as usize;
    let elem = set.e[newp];
    let mut oldp = newp + 1;
    loop {
        // while (((newp++)->p= (oldp++)->p)) ;   /* copy remaining elements and NULL */
        let v = set.e[oldp];
        set.e[newp] = v;
        newp += 1;
        oldp += 1;
        if v == 0 {
            break;
        }
    }
    let s = set.size_slot();
    set.set_size_slot(s - 1);
    if s == 0 {
        let m = set.maxsize;
        set.set_size_slot(m);
    }
    elem
}

/// `qh_setdelsorted(set, oldelem)` (qset_r.c 506-524): deletes oldelem from a sorted set (the rest move down);
/// returns it, or NULL.
pub fn qh_setdelsorted(set: Option<&mut SetT>, oldelem: usize) -> usize {
    let Some(set) = set else { return 0 };
    let mut newp = 0usize;
    while set.e[newp] != oldelem && set.e[newp] != 0 {
        newp += 1;
    }
    if set.e[newp] != 0 {
        let mut oldp = newp + 1;
        loop {
            let v = set.e[oldp];
            set.e[newp] = v;
            newp += 1;
            oldp += 1;
            if v == 0 {
                break;
            }
        }
        let s = set.size_slot();
        set.set_size_slot(s - 1);
        if s == 0 {
            let m = set.maxsize;
            set.set_size_slot(m);
        }
        return oldelem;
    }
    0
}

/// `qh_setequal(setA, setB)` (qset_r.c 589-607): 1 if the two sets have the same elements in the same order.
pub fn qh_setequal(set_a: Option<&SetT>, set_b: Option<&SetT>) -> i32 {
    let size_a = set_a.map_or(0, |s| s.returnsize());
    let size_b = set_b.map_or(0, |s| s.returnsize());
    if size_a != size_b {
        return 0;
    }
    if size_a == 0 {
        return 1;
    }
    let (a, b) = (set_a.expect("set"), set_b.expect("set"));
    if a.e[..size_a as usize] == b.e[..size_a as usize] {
        return 1;
    }
    0
}

/// `qh_setfree(qh, setp)` (qset_r.c 718-731): frees *setp and sets it to NULL.
pub fn qh_setfree(_qhmem: &mut QhMemT, setp: &mut Option<SetT>) {
    *setp = None;
}

/// `qh_setin(set, setelem)` (qset_r.c 797-806): 1 if setelem is in set.
pub fn qh_setin(set: Option<&SetT>, setelem: usize) -> i32 {
    let Some(set) = set else { return 0 };
    for elem in set.elements() {
        if elem == setelem {
            return 1;
        }
    }
    0
}

/// `qh_setindex(set, atelem)` (qset_r.c 823-840): the index of atelem in set, or -1.
pub fn qh_setindex(set: Option<&SetT>, atelem: usize) -> i32 {
    let Some(set) = set else { return -1 };
    let size = set.returnsize();
    if size > set.maxsize {
        return -1;
    }
    for i in 0..size {
        if set.e[i as usize] == atelem {
            return i;
        }
    }
    -1
}

/// `qh_setlarger(qh, oldsetp)` (qset_r.c 863-891): returns a larger set with the same elements (the size
/// `qh_setlarger_quick` gives, or 3 for a NULL set); a temporary set is replaced on the temporary stack.
pub fn qh_setlarger(qhmem: &mut QhMemT, oldsetp: &mut Option<SetT>) {
    let newset;
    if let Some(oldset) = oldsetp.as_ref() {
        let setsize = oldset.returnsize();
        qhmem.cntlarger += 1;
        qhmem.totlarger += setsize + 1;
        let mut newsize = 0;
        qh_setlarger_quick(qhmem, setsize, &mut newsize);
        let mut ns = qh_setnew(qhmem, newsize);
        for k in 0..=(setsize as usize) {
            ns.e[k] = oldset.e[k];
        }
        ns.set_size_slot(setsize + 1);
        // FOREACHset_((setT *)qh->qhmem.tempstack) { if (set == oldset) *(setp-1)= newset; }
        if let Some(stack) = qhmem.tempstack.as_mut() {
            let mut k = 0usize;
            while stack.e[k] != 0 {
                if stack.e[k] == oldset.id {
                    stack.e[k] = ns.id;
                }
                k += 1;
            }
        }
        newset = ns;
        qh_setfree(qhmem, oldsetp);
    } else {
        newset = qh_setnew(qhmem, 3);
    }
    *oldsetp = Some(newset);
}

/// `qh_setlarger_quick(qh, setsize, newsize)` (qset_r.c 909-923): the new size for a set of setsize elements
/// (2x, or the last quick set when that is between 1.33x and 2x); 1 if it fits in quick memory.
pub fn qh_setlarger_quick(qhmem: &QhMemT, setsize: i32, newsize: &mut i32) -> i32 {
    *newsize = 2 * setsize;
    let lastquickset = (qhmem.LASTsize - SIZEOF_SET_T) / SETELEMSIZE; // matches size computation in qh_setnew
    if *newsize <= lastquickset {
        return 1;
    }
    if setsize + 4 > lastquickset {
        return 0;
    }
    if setsize + setsize / 3 <= lastquickset {
        *newsize = lastquickset;
        return 1;
    }
    0
}

/// `qh_setlast(set)` (qset_r.c 937-950): the last element of set, or NULL.
pub fn qh_setlast(set: Option<&SetT>) -> usize {
    if let Some(set) = set {
        let size = set.size_slot();
        if size == 0 {
            return set.e[(set.maxsize - 1) as usize];
        } else if size > 1 {
            return set.e[(size - 2) as usize];
        }
    }
    0
}

/// `qh_setnew(qh, setsize)` (qset_r.c 966-991): a new set with room for at least setsize elements, rounded up to
/// the memory manager's size for a short allocation.
pub fn qh_setnew(qhmem: &mut QhMemT, setsize: i32) -> SetT {
    let mut setsize = setsize;
    if setsize == 0 {
        setsize += 1;
    }
    let size = SIZEOF_SET_T + setsize * SETELEMSIZE;
    if size > 0 && size <= qhmem.LASTsize {
        // qh_memalloc_(qh, size, freelistp, set, setT);
        let sizereceived = qhmem.sizetable[qhmem.indextable[size as usize] as usize];
        if sizereceived > size {
            setsize += (sizereceived - size) / SETELEMSIZE;
        }
    }
    let id = qhmem.next_set_id;
    qhmem.next_set_id += 1;
    let mut set = SetT { id, maxsize: setsize, e: vec![0; setsize as usize + 1] };
    set.set_size_slot(1);
    set.e[0] = 0;
    set
}

/// `qh_setreplace(qh, set, oldelem, newelem)` (qset_r.c 1122-1137): replaces oldelem by newelem.
pub fn qh_setreplace(set: &mut SetT, oldelem: usize, newelem: usize) {
    let mut elemp = 0usize;
    while set.e[elemp] != oldelem && set.e[elemp] != 0 {
        elemp += 1;
    }
    if set.e[elemp] != 0 {
        set.e[elemp] = newelem;
    } else {
        panic!("qhull internal error (qh_setreplace): elem {oldelem:#x} not found in set");
    }
}

/// `qh_setsize(qh, set)` (qset_r.c 1154-1170): the number of elements of set (0 for NULL).
pub fn qh_setsize(set: Option<&SetT>) -> i32 {
    let Some(set) = set else { return 0 };
    let mut size = set.size_slot();
    if size != 0 {
        size -= 1;
        if size > set.maxsize {
            panic!("qhull internal error (qh_setsize): current set size {size} is greater than maximum size {}", set.maxsize);
        }
    } else {
        size = set.maxsize;
    }
    size
}

/// `qh_settemp(qh, setsize)` (qset_r.c 1189-1199): a new set pushed on the temporary stack.
pub fn qh_settemp(qhmem: &mut QhMemT, setsize: i32) -> SetT {
    let newset = qh_setnew(qhmem, setsize);
    let mut stack = qhmem.tempstack.take();
    qh_setappend(qhmem, &mut stack, newset.id);
    qhmem.tempstack = stack;
    newset
}

/// `qh_settempfree(qh, set)` (qset_r.c 1217-1231): pops *set from the temporary stack and frees it.
pub fn qh_settempfree(qhmem: &mut QhMemT, set: &mut Option<SetT>) {
    let Some(id) = set.as_ref().map(|s| s.id) else { return };
    let stackedset = qh_settemppop(qhmem);
    if stackedset != id {
        panic!("qhull internal error (qh_settempfree): set {id:#x} is not at top of tempstack");
    }
    qh_setfree(qhmem, set);
}

/// `qh_settemppop(qh)` (qset_r.c 1264-1277): pops and returns the set (its id) at the top of the temporary stack.
pub fn qh_settemppop(qhmem: &mut QhMemT) -> usize {
    let stackedset = qh_setdellast(qhmem.tempstack.as_mut());
    if stackedset == 0 {
        panic!("qhull internal error (qh_settemppop): pop from empty temporary stack");
    }
    stackedset
}

/// `qh_settemppush(qh, set)` (qset_r.c 1290-1303): pushes set on the temporary stack.
pub fn qh_settemppush(qhmem: &mut QhMemT, set: Option<&SetT>) {
    let Some(set) = set else {
        panic!("qhull error (qh_settemppush): can not push a NULL temp");
    };
    let mut stack = qhmem.tempstack.take();
    qh_setappend(qhmem, &mut stack, set.id);
    qhmem.tempstack = stack;
}

/// `qh_settruncate(qh, set, size)` (qset_r.c 1318-1326): truncates set to size elements.
pub fn qh_settruncate(set: &mut SetT, size: i32) {
    if size < 0 || size > set.maxsize {
        panic!("qhull internal error (qh_settruncate): size {size} out of bounds for set:");
    }
    set.set_size_slot(size + 1); // maybe overwritten
    set.e[size as usize] = 0;
}

/// `qh_setunique(qh, set, elem)` (qset_r.c 1342-1348): appends elem to *set unless it is there; 1 if appended.
pub fn qh_setunique(qhmem: &mut QhMemT, set: &mut Option<SetT>, elem: usize) -> i32 {
    if qh_setin(set.as_ref(), elem) == 0 {
        qh_setappend(qhmem, set, elem);
        return 1;
    }
    0
}

/// `qh_setzero(qh, set, idx, size)` (qset_r.c 1370-1381): zeroes the elements from idx to size (and the NULL
/// terminator), making size the actual size.
pub fn qh_setzero(set: &mut SetT, idx: i32, size: i32) {
    if idx < 0 || idx >= size || size > set.maxsize {
        panic!("qhull internal error (qh_setzero): index {idx} or size {size} out of bounds for set:");
    }
    set.set_size_slot(size + 1); // may be overwritten
    let count = size - idx + 1; // +1 for NULL terminator
    for k in 0..count as usize {
        set.e[idx as usize + k] = 0;
    }
}

/// `qh_setcompact(qh, set)` (qset_r.c 278-296): removes the NULL elements of set.
pub fn qh_setcompact(set: Option<&mut SetT>) {
    let Some(set) = set else { return };
    let size = set.returnsize() as usize;
    let (mut destp, mut elemp) = (0usize, 0usize);
    let endp = size;
    loop {
        let v = set.e[elemp];
        set.e[destp] = v;
        destp += 1;
        elemp += 1;
        if v == 0 {
            destp -= 1;
            if elemp > endp {
                break;
            }
        }
    }
    qh_settruncate(set, destp as i32);
}

/// `qh_setequal_except(setA, skipelemA, setB, skipelemB)` (qset_r.c 631-661): 1 if the sets are equal except
/// for skipelemA and skipelemB (any one element of setB when skipelemB is NULL).
pub fn qh_setequal_except(set_a: &SetT, skipelem_a: usize, set_b: &SetT, skipelem_b: usize) -> i32 {
    let (mut elem_a, mut elem_b) = (0usize, 0usize);
    let mut skipelem_b = skipelem_b;
    let mut skip = 0;
    loop {
        if set_a.e[elem_a] == skipelem_a {
            skip += 1;
            elem_a += 1;
        }
        if skipelem_b != 0 {
            if set_b.e[elem_b] == skipelem_b {
                skip += 1;
                elem_b += 1;
            }
        } else if set_a.e[elem_a] != set_b.e[elem_b] {
            skip += 1;
            skipelem_b = set_b.e[elem_b];
            elem_b += 1;
            if skipelem_b == 0 {
                return 0;
            }
        }
        if set_a.e[elem_a] == 0 {
            break;
        }
        let (a, b) = (set_a.e[elem_a], set_b.e[elem_b]);
        elem_a += 1;
        elem_b += 1;
        if a != b {
            return 0;
        }
    }
    if skip != 2 || set_b.e[elem_b] != 0 {
        return 0;
    }
    1
}

/// `qh_setequal_skip(setA, skipA, setB, skipB)` (qset_r.c 679-698): 1 if the sets are equal except for the
/// skipA-th element of setA and the skipB-th of setB.
pub fn qh_setequal_skip(set_a: &SetT, skip_a: i32, set_b: &SetT, skip_b: i32) -> i32 {
    let (mut elem_a, mut elem_b) = (0usize, 0usize);
    let (skip_ap, skip_bp) = (skip_a as usize, skip_b as usize);
    loop {
        if elem_a == skip_ap {
            elem_a += 1;
        }
        if elem_b == skip_bp {
            elem_b += 1;
        }
        if set_a.e[elem_a] == 0 {
            break;
        }
        let (a, b) = (set_a.e[elem_a], set_b.e[elem_b]);
        elem_a += 1;
        elem_b += 1;
        if a != b {
            return 0;
        }
    }
    if set_b.e[elem_b] != 0 {
        return 0;
    }
    1
}

/// `qh_setnew_delnthsorted(qh, set, size, nth, prepend)` (qset_r.c 1009-1083): a new sorted set without set's nth
/// element, with `prepend` empty slots at its front.
pub fn qh_setnew_delnthsorted(qhmem: &mut QhMemT, set: &SetT, size: i32, nth: i32, prepend: i32) -> SetT {
    let tailsize = size - nth - 1;
    if tailsize < 0 {
        panic!("qhull internal error (qh_setnew_delnthsorted): nth {nth} is out-of-bounds for set:");
    }
    let newsize = size - 1 + prepend;
    let mut newset = qh_setnew(qhmem, newsize);
    newset.set_size_slot(newsize + 1); // may be overwritten
    let mut oldp = 0usize;
    let mut newp = prepend as usize;
    // switch (nth): the first nth elements (cases 0-4 one by one, else memcpy: the same copy)
    for _ in 0..nth {
        newset.e[newp] = set.e[oldp];
        newp += 1;
        oldp += 1;
    }
    oldp += 1;
    // switch (tailsize): the remaining tailsize elements
    for _ in 0..tailsize {
        newset.e[newp] = set.e[oldp];
        newp += 1;
        oldp += 1;
    }
    newset.e[newp] = 0;
    newset
}

/// `qh_setcheck(qh, set, tname, id)` (qset_r.c 236-262): a set's actual size within its maximum and its NULL
/// terminator; an error ends qhull (`qh_errexit`, here a panic).
pub fn qh_setcheck(set: Option<&SetT>, tname: &str, id: u32) {
    let Some(set) = set else { return };
    let size = set.returnsize();
    let maxsize = set.maxsize;
    if size > maxsize || maxsize == 0 {
        panic!("qhull internal error (qh_setcheck): actual size {size} of {tname}{id} is greater than max size {maxsize}");
    } else if set.e[size as usize] != 0 {
        panic!("qhull internal error (qh_setcheck): {tname}{id}(size {} max {maxsize}) is not null terminated.", size - 1);
    }
}
