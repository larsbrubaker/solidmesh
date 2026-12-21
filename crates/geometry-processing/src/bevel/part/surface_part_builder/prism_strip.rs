//! Each station holds the lower and upper ends of a prism edge. The
//! final two vertices are the cap centers. Each step closes one wall
//! and both of its cap edges, including the last-to-first seam.
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    requires 3<=n,2*n+2<=i32::MAX,0<=i<n,
    ensures ({
        let j=if i+1==n {0int}else{i+1};
        &&& r[0][0]==2*i && r[0][1]==2*j && r[0][2]==2*j+1
        &&& r[1][0]==2*i && r[1][1]==2*j+1 && r[1][2]==2*i+1
        &&& r[2][0]==2*n && r[2][1]==2*j && r[2][2]==2*i
        &&& r[3][0]==2*n+1 && r[3][1]==2*i+1 && r[3][2]==2*j+1
    }),
    forall|k:int|0<=k<4 ==> {
        let t=#[trigger] r[k];
        &&& 0<=t[0]<2*n+2 && 0<=t[1]<2*n+2 && 0<=t[2]<2*n+2
        &&& t[0]!=t[1] && t[1]!=t[2] && t[2]!=t[0]
    },
))]
pub(super) fn strip(n: i32, i: i32) -> [[i32; 3]; 4] {
    let a = 2 * i;
    let b = if i + 1 == n { 0 } else { a + 2 };
    [
        [a, b, b + 1],
        [a, b + 1, a + 1],
        [2 * n, b, a],
        [2 * n + 1, a + 1, b + 1],
    ]
}

#[cfg(verus_keep_ghost)]
verus! {
fn seams(n:i32,i:i32)
    requires 3<=n,2*n+2<=i32::MAX,0<=i<n,
{
    let s=strip(n,i);
    let t=strip(n,if i+1==n{0}else{i+1});
    // Interior diagonal, cap rims, vertical seam and both cap spokes.
    assert((s[0][2],s[0][0])==(s[1][1],s[1][0]));
    assert((s[0][0],s[0][1])==(s[2][2],s[2][1]));
    assert((s[1][1],s[1][2])==(s[3][2],s[3][1]));
    assert((s[0][1],s[0][2])==(t[1][0],t[1][2]));
    assert((s[2][0],s[2][1])==(t[2][0],t[2][2]));
    assert((s[3][2],s[3][0])==(t[3][1],t[3][0]));
}
}

// Corner coordinates in half-setback units. A point on a face keeps
// one zero coordinate. The mitre lies on all three cutting planes.
#[cfg_attr(verus_keep_ghost,verus_spec(p =>
    requires 0<=i<4,
    ensures
        forall|k:int|0<=k<3 ==> #[trigger] p[k]==(if i==3{1i32}else if i==k{0i32}else{2i32}),
        p[0]+p[1]>=2,p[1]+p[2]>=2,p[2]+p[0]>=2,
        (p[0]+p[1]==2 && p[1]+p[2]==2 && p[2]+p[0]==2)==(i==3),
))]
pub(super) fn setback(i: usize) -> [i32; 3] {
    match i {
        0 => [0, 2, 2],
        1 => [2, 0, 2],
        2 => [2, 2, 0],
        _ => [1, 1, 1],
    }
}

#[cfg(verus_keep_ghost)]
verus! {
fn common_corner(k:usize)
    requires k<3,
{
    let u=(k+1)%3;
    let v=(k+2)%3;
    let a=setback(u);
    let b=setback(v);
    let c=setback(3);
    // The corner triangle of each band lies in its own cut plane.
    assert(a[u as int]+a[v as int]==2 && b[u as int]+b[v as int]==2 && c[u as int]+c[v as int]==2);
    assert(a[u as int]==0 && b[v as int]==0 && c[u as int]==1 && c[v as int]==1);
}
}

// A triangular corner cell is one triangle on the outer row and
// two elsewhere. Every corner indexes the same n+1 sine samples.
#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    requires 0<=i,0<=j,i+j<n,
    ensures
        r.1.is_some()==(i+j+1<n),
        forall|k:int|0<=k<3 ==> {
            let p=#[trigger] r.0[k];
            &&& 0<=p[0]<=n && 0<=p[1]<=n && 0<=p[2]<=n
            &&& p[0]+p[1]+p[2]==n
        },
        r.0[0][0]==i && r.0[0][1]==j,
        r.0[1][0]==i+1 && r.0[1][1]==j,
        r.0[2][0]==i && r.0[2][1]==j+1,
        r.1.is_some() ==> ({
            let p=r.1.unwrap();
            p[0]==i+1 && p[1]==j+1 && 0<=p[2]<=n && p[0]+p[1]+p[2]==n
        }),
))]
pub(super) fn cell(n: i32, i: i32, j: i32) -> ([[i32; 3]; 3], Option<[i32; 3]>) {
    let k = n - i - j;
    let extra = if k >= 2 {
        Some([i + 1, j + 1, k - 2])
    } else {
        None
    };
    ([[i, j, k], [i + 1, j, k - 1], [i, j + 1, k - 1]], extra)
}

// Cutter stations are pairs of start/end vertices. Cap fans start
// at the first station, so neither incident wall adds cap triangles.
#[cfg_attr(verus_keep_ghost,verus_spec(r=>
    requires 3<=n<=4098,0<=i<n,
    ensures ({
        let j=if i+1==n {0int}else{i+1};
        &&& r.0==2*i && r.1==2*j
        &&& 0<=r.0<r.0+1<2*n && 0<=r.1<r.1+1<2*n
        &&& r.0+1<r.1 || r.1+1<r.0
        &&& r.2==(0<i<n-1)
        &&& r.2 ==> 1<r.0<r.1
    }),
))]
pub(super) fn cutter_wall(n: i32, i: i32) -> (i32, i32, bool) {
    let a = 2 * i;
    let b = if i + 1 == n { 0 } else { a + 2 };
    (a, b, a != 0 && b != 0)
}

// Adjacent CCW rings share the diagonal in reverse order. The last
// pair wraps to the first station without crossing into another ring.
#[cfg_attr(verus_keep_ghost,verus_spec(r=>
    requires 3<=n,0<=base,base+2*n<=i32::MAX,0<=i<n,
    ensures ({
        let j=if i+1==n {0int}else{i+1};
        &&& r[0][0]==base+i && r[0][1]==base+j && r[0][2]==base+n+j
        &&& r[1][0]==r[0][0] && r[1][1]==r[0][2] && r[1][2]==base+n+i
        &&& base<=r[0][0]<base+n && base<=r[0][1]<base+n
        &&& base+n<=r[0][2]<base+2*n && base+n<=r[1][2]<base+2*n
        &&& r[0][0]!=r[0][1] && r[1][1]!=r[1][2]
    }),
))]
pub(super) fn band(base: i32, n: i32, i: i32) -> [[i32; 3]; 2] {
    let a = base + i;
    let b = if i + 1 == n { base } else { a + 1 };
    [[a, b, b + n], [a, b + n, a + n]]
}
