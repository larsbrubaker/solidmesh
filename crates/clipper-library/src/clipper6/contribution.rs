//! Clipper 6.4.2 edge contributions for MatterCAD paths. Subject and clip
//! may have different fill rules. An open edge has zero winding delta.
#[cfg(verus_keep_ghost)]
use vstd::prelude::*;

#[cfg_attr(verus_keep_ghost, verus_verify)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClipType {
    Intersection,
    Union,
    Difference,
    Xor,
}

#[cfg_attr(verus_keep_ghost, verus_verify)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PolyType {
    Subject,
    Clip,
}

#[cfg_attr(verus_keep_ghost, verus_verify)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PolyFillType {
    EvenOdd,
    NonZero,
    Positive,
    Negative,
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn filled(rule:PolyFillType,n:int)->bool {
    match rule {
        PolyFillType::EvenOdd => n%2==1,
        PolyFillType::NonZero => n!=0,
        PolyFillType::Positive => n>0,
        PolyFillType::Negative => n<0,
    }
}

pub(crate) open spec fn result(op:ClipType,subject:bool,clip:bool)->bool {
    match op {
        ClipType::Intersection=>subject && clip,
        ClipType::Union=>subject || clip,
        ClipType::Difference=>subject && !clip,
        ClipType::Xor=>subject != clip,
    }
}
pub(crate) open spec fn side(op:ClipType,path:PolyType,a:bool,b:bool)->bool {
    match path {
        PolyType::Subject=>result(op,a,b),
        PolyType::Clip=>result(op,b,a),
    }
}

pub(crate) open spec fn boundary(op:ClipType,path:PolyType,rule:PolyFillType,w:int,other:bool)->bool {
    let near=if w<0 {w+1} else {w-1};
    side(op,path,filled(rule,w),other)!=side(op,path,filled(rule,near),other)
}

// Clipper 6 encodes line eligibility in its own winding. Under EvenOdd
// the inside flag is inverted. A negative winding rule admits -1.
pub(crate) open spec fn line(op:ClipType,rule:PolyFillType,w:int,other:bool)->bool {
    let eligible=(w==1 || w== -1) && filled(rule,w) && (rule!=PolyFillType::EvenOdd || w==1);
    eligible && (if op==ClipType::Intersection {other} else {!other})
}
}

#[inline]
#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    requires open ==> path==PolyType::Subject, !open ==> w!=0,
        alt==PolyFillType::EvenOdd ==> 0<=other<=1,
    ensures r==(if open {line(op,rule,w as int,filled(alt,other as int))}
        else {boundary(op,path,rule,w as int,filled(alt,other as int))}),
))]
pub(super) fn contributes(
    op: ClipType,
    path: PolyType,
    rule: PolyFillType,
    alt: PolyFillType,
    open: bool,
    w: i32,
    other: i32,
) -> bool {
    let eligible = match rule {
        PolyFillType::EvenOdd => !open || w == 1,
        PolyFillType::NonZero => w == 1 || w == -1,
        PolyFillType::Positive => w == 1,
        PolyFillType::Negative => w == -1,
    };
    if !eligible {
        return false;
    }
    let inside = match alt {
        PolyFillType::EvenOdd | PolyFillType::NonZero => other != 0,
        PolyFillType::Positive => other > 0,
        PolyFillType::Negative => other < 0,
    };
    match op {
        ClipType::Intersection => inside,
        ClipType::Union => !inside,
        ClipType::Difference => match path {
            PolyType::Subject => !inside,
            PolyType::Clip => inside,
        },
        ClipType::Xor => !open || !inside,
    }
}

#[cfg(verus_keep_ghost)]
verus! {
pub(crate) open spec fn right(w:int,d:int)->int {
    if (w>0)==(d>0) {w} else if w>0 {w-1} else {w+1}
}
pub(crate) open spec fn farther(w:int,dx:int)->int {
    if dx>0 && w>=0 || dx<0 && w<=0 {w+dx} else {w}
}
// Clipper 6 uses one step away from zero to mark a line inside a
// nonzero region. An outside line gets the marker 1.
pub(crate) open spec fn marker(w:int)->int {
    if w<0 {w-1} else {w+1}
}
}

#[inline]
#[cfg_attr(verus_keep_ghost,verus_spec(r =>
    requires w!=0, d==1 || d== -1, -1<=dx<=1,
        dx==0 ==> i32::MIN<=marker(right(w as int,d as int))<=i32::MAX,
        dx!=0 ==> i32::MIN<=right(w as int,d as int)+dx<=i32::MAX,
    ensures r!=0,
        dx==0 ==> r==marker(right(w as int,d as int)),
        dx!=0 ==> r==farther(right(w as int,d as int),dx as int) &&
            right(r as int,dx as int)==right(w as int,d as int)+dx,
))]
pub(super) fn advance(w: i32, d: i32, dx: i32) -> i32 {
    if (w > 0) != (d > 0) {
        if w == 1 || w == -1 {
            return if dx == 0 { 1 } else { dx };
        }
        if dx == d {
            w + dx
        } else {
            w
        }
    } else if dx == 0 {
        if w < 0 {
            w - 1
        } else {
            w + 1
        }
    } else if d != dx {
        w
    } else {
        w + dx
    }
}
