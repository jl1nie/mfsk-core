// SPDX-License-Identifier: GPL-3.0-only
//! A stable insertion sort for the short lists of the cells flows (a slot's candidates, its OSD attempts: tens, at most a few
//! hundred). `core`'s `sort_by` links its driftsort and a merge-sort for each element type (0.4-0.5 KB each plus `memmove`
//! in an armv7a image, `docs/notes/ICAP_FIT.md`); this is one small loop per type. Stable, like `sort_by`: for a comparator
//! that is a total preorder the result is the same slice. Held to `sort_by` by `insertion_sort_is_stable_sort`.

use core::cmp::Ordering;

/// Sorts `v` by `cmp`, stably (equal elements keep their order), in `O(n^2)` compares: for short slices only.
pub(crate) fn insertion_sort_by<T>(v: &mut [T], mut cmp: impl FnMut(&T, &T) -> Ordering) {
    for i in 1..v.len() {
        let mut j = i;
        while j > 0 && cmp(&v[j - 1], &v[j]) == Ordering::Greater {
            v.swap(j - 1, j);
            j -= 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::insertion_sort_by;
    use alloc::vec::Vec;

    #[test]
    fn insertion_sort_is_stable_sort() {
        let mut x = 0x2545_f491_4f6c_dd1du64;
        for len in 0..200usize {
            for _ in 0..20 {
                // keys with many ties (0..8) and their original positions, so stability shows
                let v: Vec<(u8, usize)> = (0..len)
                    .map(|i| {
                        x ^= x << 13;
                        x ^= x >> 7;
                        x ^= x << 17;
                        ((x % 8) as u8, i)
                    })
                    .collect();
                let mut a = v.clone();
                let mut b = v;
                a.sort_by_key(|p| core::cmp::Reverse(p.0));
                insertion_sort_by(&mut b, |p, q| q.0.cmp(&p.0));
                assert_eq!(a, b, "len {len}");
            }
        }
    }
}
