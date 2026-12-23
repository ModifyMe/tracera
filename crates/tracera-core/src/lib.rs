pub mod board;
pub mod geom_exact;
pub mod guardrails;
pub mod ir_json;
pub mod json;
pub mod panel;
pub mod plugin;
pub mod refdes;
pub mod rules;
pub mod schematic;
pub mod spatial;
pub mod stroke_font;
pub mod trace;
pub mod verify;

pub use board::*;
pub use geom_exact::*;
pub use guardrails::*;
pub use ir_json::*;
pub use panel::*;
pub use plugin::*;
pub use refdes::*;
pub use rules::*;
pub use schematic::*;
pub use spatial::*;
pub use trace::*;
pub use verify::*;

/// Compact, deterministic, stable in-place merge sort.
///
/// Erases the comparator closure behind `&mut dyn FnMut` so each element type `T`
/// monomorphizes one tiny machine-code body instead of `std::slice::sort`'s
/// per-closure `driftsort` instantiation.
pub fn compact_sort_by<T, F: FnMut(&T, &T) -> std::cmp::Ordering>(s: &mut [T], mut cmp: F) {
    compact_sort_by_dyn(s, &mut cmp);
}

/// Compact, deterministic, stable key-based sort built on [`compact_sort_by`].
pub fn compact_sort_by_key<T, K: Ord, F: FnMut(&T) -> K>(s: &mut [T], mut f: F) {
    compact_sort_by_dyn(s, &mut |a, b| f(a).cmp(&f(b)));
}

/// Compact, deterministic, stable ascending sort for `Ord` slices built on [`compact_sort_by`].
pub fn compact_sort<T: Ord>(s: &mut [T]) {
    compact_sort_by_dyn(s, &mut Ord::cmp);
}

/// Type-erased front end: the merge sort runs once, non-generically, on an index permutation
/// (same data-oblivious algorithm => the exact same comparison sequence and result as sorting the
/// elements directly) and is applied in place by the shared `sort_perm`; each `T` only adds a
/// compare and a swap closure.
#[inline(never)]
fn compact_sort_by_dyn<T>(s: &mut [T], cmp: &mut dyn FnMut(&T, &T) -> std::cmp::Ordering) {
    if s.len() <= 1 {
        return;
    }
    let n = s.len();
    let p = s.as_mut_ptr();
    // SAFETY: `sort_perm` calls `cmp` only during the index sort and `swap` only afterwards
    // (never interleaved), always with indices `< n`, so no shared and mutable access overlap.
    sort_perm(
        n,
        &mut |a: &usize, b: &usize| unsafe { cmp(&*p.add(*a), &*p.add(*b)) },
        &mut |a, b| unsafe { std::ptr::swap(p.add(a), p.add(b)) },
    );
}

/// Sort `0..n` by `cmp`, then apply that permutation in place through `swap` (`s[i] <- old
/// s[idx[i]]`, one swap per cycle element). Non-generic: every `T` only adds two tiny closures.
#[inline(never)]
fn sort_perm(n: usize, cmp: &mut IdxCmp<'_>, swap: &mut dyn FnMut(usize, usize)) {
    let mut idx: Vec<usize> = (0..n).collect();
    sort_idx(&mut idx, cmp);
    let mut done = vec![false; n];
    for start in 0..n {
        let mut cur = start;
        while !done[cur] {
            done[cur] = true;
            let nxt = idx[cur];
            if nxt == start {
                break;
            }
            swap(cur, nxt);
            cur = nxt;
        }
    }
}

type IdxCmp<'a> = dyn FnMut(&usize, &usize) -> std::cmp::Ordering + 'a;

fn sort_idx(s: &mut [usize], cmp: &mut IdxCmp<'_>) {
    let n = s.len();
    if n <= 1 {
        return;
    }
    let mid = n / 2;
    sort_idx(&mut s[..mid], cmp);
    sort_idx(&mut s[mid..], cmp);
    merge_in_place(s, mid, cmp);
}

fn merge_in_place(s: &mut [usize], mid: usize, cmp: &mut IdxCmp<'_>) {
    use std::cmp::Ordering;
    let n = s.len();
    if mid == 0 || mid == n || cmp(&s[mid - 1], &s[mid]) != Ordering::Greater {
        return;
    }
    if n == 2 {
        s.swap(0, 1);
        return;
    }
    let a = mid / 2;
    let mut lo = mid;
    let mut hi = n;
    while lo < hi {
        let m = lo + (hi - lo) / 2;
        if cmp(&s[m], &s[a]) == Ordering::Less {
            lo = m + 1;
        } else {
            hi = m;
        }
    }
    if mid < lo {
        s[a..mid].reverse();
        s[mid..lo].reverse();
        s[a..lo].reverse();
    }
    let new_mid = a + (lo - mid);
    merge_in_place(&mut s[..new_mid], a, cmp);
    merge_in_place(&mut s[new_mid + 1..], mid - a - 1, cmp);
}

#[cfg(test)]
mod compact_sort_tests {
    use super::*;

    #[test]
    fn compact_sort_matches_std_and_is_stable() {
        for n in [0usize, 1, 2, 3, 4, 5, 7, 16, 63, 257, 1024] {
            let mut x: u64 = 0x9e37_79b9_7f4a_7c15 ^ (n as u64);
            let mut input: Vec<(i32, usize)> = Vec::with_capacity(n);
            for idx in 0..n {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                // Deliberately small key range to heavily exercise stability on ties
                let key = ((x % 17) as i32) - 8;
                input.push((key, idx));
            }
            let mut expected = input.clone();
            expected.sort_by_key(|a| a.0);

            let mut actual = input.clone();
            compact_sort_by(&mut actual, |a, b| a.0.cmp(&b.0));
            assert_eq!(actual, expected, "stability mismatch for n={}", n);

            let mut actual_key = input.clone();
            compact_sort_by_key(&mut actual_key, |x| x.0);
            assert_eq!(actual_key, expected, "key sort stability mismatch for n={}", n);
        }

        let mut rev: Vec<i32> = (0..200).rev().collect();
        compact_sort(&mut rev);
        assert_eq!(rev, (0..200).collect::<Vec<_>>());
    }
}
