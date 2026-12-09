#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SE3 {
    pub rot: [[f64; 3]; 3],
    pub trans: [f64; 3],
}

impl SE3 {
    pub fn identity() -> Self {
        Self {
            rot: [
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            trans: [0.0, 0.0, 0.0],
        }
    }

    pub fn rot_z(angle: f64) -> Self {
        let (s, c) = angle.sin_cos();
        Self {
            rot: [
                [c, -s, 0.0],
                [s, c, 0.0],
                [0.0, 0.0, 1.0],
            ],
            trans: [0.0, 0.0, 0.0],
        }
    }

    pub fn translation(x: f64, y: f64, z: f64) -> Self {
        Self {
            rot: Self::identity().rot,
            trans: [x, y, z],
        }
    }

    pub fn mul(&self, rhs: &Self) -> Self {
        let mut rot = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                rot[i][j] = self.rot[i][0] * rhs.rot[0][j]
                    + self.rot[i][1] * rhs.rot[1][j]
                    + self.rot[i][2] * rhs.rot[2][j];
            }
        }
        let mut trans = [0.0; 3];
        for i in 0..3 {
            trans[i] = self.trans[i]
                + self.rot[i][0] * rhs.trans[0]
                + self.rot[i][1] * rhs.trans[1]
                + self.rot[i][2] * rhs.trans[2];
        }
        Self { rot, trans }
    }

    pub fn to_matrix(&self) -> [[f64; 4]; 4] {
        [
            [self.rot[0][0], self.rot[0][1], self.rot[0][2], self.trans[0]],
            [self.rot[1][0], self.rot[1][1], self.rot[1][2], self.trans[1]],
            [self.rot[2][0], self.rot[2][1], self.rot[2][2], self.trans[2]],
            [0.0, 0.0, 0.0, 1.0],
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::SE3;
    use std::f64::consts::FRAC_PI_2;

    fn approx_eq(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-12
    }

    #[test]
    fn compose_rot_z_and_translation() {
        let tf = SE3::rot_z(FRAC_PI_2).mul(&SE3::translation(1.5, 0.0, 0.0));
        assert!(approx_eq(tf.trans[0], 0.0));
        assert!(approx_eq(tf.trans[1], 1.5));
        assert!(approx_eq(tf.trans[2], 0.0));

        let mat = tf.to_matrix();
        assert!(approx_eq(mat[0][1], -1.0));
        assert!(approx_eq(mat[1][0], 1.0));
        assert!(approx_eq(mat[1][3], 1.5));
        assert!(approx_eq(mat[3][3], 1.0));
    }

    #[test]
    fn identity_is_neutral() {
        let a = SE3::rot_z(0.7).mul(&SE3::translation(0.8, -0.3, 0.2));
        let left = SE3::identity().mul(&a);
        let right = a.mul(&SE3::identity());
        assert_eq!(left, a);
        assert_eq!(right, a);
    }
}
