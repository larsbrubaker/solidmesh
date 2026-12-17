//! Regression cases for directed rim matching in the shared cap validator.
use super::walks_exactly;

#[test]
fn requested_edges_cannot_close_each_other() {
    assert!(!walks_exactly(&[], &[(1, 2), (2, 1)]));
    assert!(!walks_exactly(&[], &[(1, 1)]));
}

#[test]
fn only_the_open_directed_edges_belong_on_the_rim() {
    let cap = [[0, 1, 2], [0, 2, 3]];
    let rim = [(0, 1), (1, 2), (2, 3), (3, 0)];
    assert!(walks_exactly(&cap, &rim));
    assert!(!walks_exactly(&cap, &rim[..3]));
    for extra in [(0, 1), (1, 0), (0, 2), (2, 0)] {
        let mut invalid = rim.to_vec();
        invalid.push(extra);
        assert!(!walks_exactly(&cap, &invalid));
    }
    assert!(!walks_exactly(&[[0, 1, 2], [0, 3, 2]], &rim));
    assert!(!walks_exactly(&[[0, 0, 1]], &[]));
    assert!(walks_exactly(&[], &[]));
}
