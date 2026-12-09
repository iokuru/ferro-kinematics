use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, FRAC_PI_4};

use ferro_kin::fk::{LINK_LENGTHS, forward_kinematics};
use numpy::ndarray::array;

const TOL: f64 = 1e-6;

fn analytic_two_link(q0: f64, q1: f64) -> (f64, f64, f64) {
    let l1 = LINK_LENGTHS[0];
    let l2 = LINK_LENGTHS[1] + LINK_LENGTHS[2] + LINK_LENGTHS[3];
    let theta = q0 + q1;
    let x = l1 * q0.cos() + l2 * theta.cos();
    let y = l1 * q0.sin() + l2 * theta.sin();
    (x, y, theta)
}

#[test]
fn matches_analytic_two_link_case() {
    let cases = [
        [0.0, 0.0, 0.0, 0.0],
        [FRAC_PI_2, 0.0, 0.0, 0.0],
        [0.0, FRAC_PI_2, 0.0, 0.0],
        [FRAC_PI_2, FRAC_PI_2, 0.0, 0.0],
        [FRAC_PI_4, -FRAC_PI_4, 0.0, 0.0],
        [-FRAC_PI_3, 2.0 * FRAC_PI_3, 0.0, 0.0],
    ];

    let batch = array![
        cases[0],
        cases[1],
        cases[2],
        cases[3],
        cases[4],
        cases[5],
    ];

    let (pos_only, no_tf) = forward_kinematics(batch.view(), false).unwrap();
    assert!(no_tf.is_none());
    assert_eq!(pos_only.dim(), (cases.len(), 2));

    let (pos, tf) = forward_kinematics(batch.view(), true).unwrap();
    let tf = tf.unwrap();
    assert_eq!(pos.dim(), (cases.len(), 2));
    assert_eq!(tf.dim(), (cases.len(), 4, 4));

    for (i, &[q0, q1, _, _]) in cases.iter().enumerate() {
        let (ax, ay, theta) = analytic_two_link(q0, q1);
        let (s, c) = theta.sin_cos();

        assert!((pos_only[[i, 0]] - ax).abs() < TOL);
        assert!((pos_only[[i, 1]] - ay).abs() < TOL);
        assert!((pos[[i, 0]] - ax).abs() < TOL);
        assert!((pos[[i, 1]] - ay).abs() < TOL);

        let expected = [
            [c, -s, 0.0, ax],
            [s, c, 0.0, ay],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        for r in 0..4 {
            for col in 0..4 {
                assert!((tf[[i, r, col]] - expected[r][col]).abs() < TOL);
            }
        }
    }
}
