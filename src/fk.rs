use numpy::ndarray::{Array2, Array3, ArrayView2};

use crate::math::SE3;

pub const LINK_LENGTHS: [f64; 4] = [1.0, 0.8, 0.6, 0.4];

pub fn end_effector_se3(angles: [f64; 4]) -> SE3 {
    let mut tf = SE3::identity();
    for (angle, length) in angles.into_iter().zip(LINK_LENGTHS) {
        let link = SE3::rot_z(angle).mul(&SE3::translation(length, 0.0, 0.0));
        tf = tf.mul(&link);
    }
    tf
}

pub fn forward_kinematics(
    angles: ArrayView2<'_, f64>,
    with_transforms: bool,
) -> Result<(Array2<f64>, Option<Array3<f64>>), &'static str> {
    if angles.ncols() != 4 {
        return Err("expected joint angles with shape (batch, 4)");
    }

    let batch = angles.nrows();
    let mut positions = Array2::<f64>::zeros((batch, 2));
    let mut transforms = if with_transforms {
        Some(Array3::<f64>::zeros((batch, 4, 4)))
    } else {
        None
    };

    for (b, row) in angles.rows().into_iter().enumerate() {
        let tf = end_effector_se3([row[0], row[1], row[2], row[3]]);
        positions[[b, 0]] = tf.trans[0];
        positions[[b, 1]] = tf.trans[1];
        if let Some(out_tf) = transforms.as_mut() {
            let mat = tf.to_matrix();
            for i in 0..4 {
                for j in 0..4 {
                    out_tf[[b, i, j]] = mat[i][j];
                }
            }
        }
    }

    Ok((positions, transforms))
}

#[cfg(test)]
mod tests {
    use super::forward_kinematics;
    use numpy::ndarray::array;

    #[test]
    fn zero_angles_reach_full_extension() {
        let angles = array![[0.0, 0.0, 0.0, 0.0]];
        let (pos, tf) = forward_kinematics(angles.view(), true).unwrap();
        assert!((pos[[0, 0]] - 2.8).abs() < 1e-12);
        assert!(pos[[0, 1]].abs() < 1e-12);
        let tf = tf.unwrap();
        assert!((tf[[0, 0, 3]] - 2.8).abs() < 1e-12);
        assert!((tf[[0, 3, 3]] - 1.0).abs() < 1e-12);
    }

    #[test]
    fn rejects_invalid_joint_count() {
        let bad = array![[0.0, 0.0, 0.0]];
        assert!(forward_kinematics(bad.view(), false).is_err());
    }
}
