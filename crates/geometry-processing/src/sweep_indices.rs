//! Face sweeps store each source vertex immediately before its translated
//! copy. The caps oppose one another. A wall opposes both cap edges and
//! its two triangles traverse their shared diagonal in reverse.
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg_attr(verus_keep_ghost,verus_spec(r=>
    requires 0<=a<i32::MAX,0<=b<i32::MAX,0<=c<i32::MAX,
             a!=b,b!=c,c!=a,
    ensures ({
        &&& r[0][0]==a && r[0][1]==c && r[0][2]==b
        &&& r[1][0]==r[0][0]+1 && r[1][1]==r[0][2]+1 && r[1][2]==r[0][1]+1
        &&& r[1][0]!=r[1][1] && r[1][1]!=r[1][2] && r[1][2]!=r[1][0]
    }),
))]
pub(super) fn caps(a: i32, b: i32, c: i32) -> [[i32; 3]; 2] {
    [[a, c, b], [a + 1, b + 1, c + 1]]
}

#[cfg_attr(verus_keep_ghost,verus_spec(r=>
    requires 0<=a<i32::MAX,0<=b<i32::MAX,a+1<b || b+1<a,
    ensures ({
        &&& r[0][0]==a && r[0][1]==b && r[0][2]==b+1
        &&& r[1][0]==r[0][0] && r[1][1]==r[0][2] && r[1][2]==a+1
        &&& r[0][0]!=r[0][1] && r[0][1]!=r[0][2] && r[0][2]!=r[0][0]
        &&& r[1][0]!=r[1][1] && r[1][1]!=r[1][2] && r[1][2]!=r[1][0]
    }),
))]
pub(super) fn wall(a: i32, b: i32) -> [[i32; 3]; 2] {
    [[a, b, b + 1], [a, b + 1, a + 1]]
}
