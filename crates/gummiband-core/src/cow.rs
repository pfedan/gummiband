//! A list whose copies share what they did not change.
//!
//! Every move of the improvement search works on a copy of the whole router and changes a few
//! connections in it. The lists per triangle, edge and vertex hold a list of their own for each
//! element; to copy them element by element took longer than to route the connections of a
//! typical move. Here the elements lie in blocks: a copy takes the blocks over, and only a block
//! that is written to is copied.

use std::ops::{Index, IndexMut};
use std::sync::Arc;

const BITS: usize = 7;
const BLOCK: usize = 1 << BITS;

/// See the module. Every block but the last one is full.
#[derive(Debug, Clone)]
pub struct CowVec<T> {
    blocks: Vec<Arc<Vec<T>>>,
    len: usize,
}

impl<T> Default for CowVec<T> {
    fn default() -> Self {
        CowVec {
            blocks: Vec::new(),
            len: 0,
        }
    }
}

impl<T: Clone> CowVec<T> {
    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn push(&mut self, x: T) {
        if self.len.is_multiple_of(BLOCK) {
            self.blocks.push(Arc::new(Vec::with_capacity(BLOCK)));
        }
        Arc::make_mut(self.blocks.last_mut().expect("a block with room")).push(x);
        self.len += 1;
    }

    /// Longer, with copies of `x`; a list never gets shorter.
    pub fn grow_to(&mut self, len: usize, x: T) {
        while self.len < len {
            self.push(x.clone());
        }
    }

    pub fn iter(&self) -> impl Iterator<Item = &T> {
        self.blocks.iter().flat_map(|b| b.iter())
    }
}

impl<T: Clone> FromIterator<T> for CowVec<T> {
    fn from_iter<I: IntoIterator<Item = T>>(it: I) -> Self {
        let mut v = CowVec::default();
        it.into_iter().for_each(|x| v.push(x));
        v
    }
}

impl<T> Index<usize> for CowVec<T> {
    type Output = T;
    #[inline]
    fn index(&self, i: usize) -> &T {
        &self.blocks[i >> BITS][i & (BLOCK - 1)]
    }
}

impl<T: Clone> IndexMut<usize> for CowVec<T> {
    #[inline]
    fn index_mut(&mut self, i: usize) -> &mut T {
        &mut Arc::make_mut(&mut self.blocks[i >> BITS])[i & (BLOCK - 1)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_copy_keeps_its_own_elements() {
        let mut a: CowVec<Vec<u32>> = (0..1000).map(|i| vec![i]).collect();
        let mut b = a.clone();
        b[300].push(7);
        b.push(vec![1]);
        b.grow_to(1100, Vec::new());
        a[301].clear();
        assert_eq!((a.len(), b.len()), (1000, 1100));
        assert_eq!((a[300].as_slice(), b[300].as_slice()), (&[300][..], &[300, 7][..]));
        assert_eq!((a[301].len(), b[301].len()), (0, 1));
        assert_eq!(b.iter().filter(|x| x.is_empty()).count(), 99);
        // what neither wrote to is still one block
        assert!(Arc::ptr_eq(&a.blocks[0], &b.blocks[0]));
    }
}
