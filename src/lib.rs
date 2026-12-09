pub mod fk;
pub mod math;

use numpy::{IntoPyArray, PyReadonlyArray2};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

#[pyfunction]
#[pyo3(signature = (angles, return_transforms = false))]
fn forward_kinematics(
    py: Python<'_>,
    angles: PyReadonlyArray2<'_, f64>,
    return_transforms: bool,
) -> PyResult<Py<PyAny>> {
    let (positions, transforms) = fk::forward_kinematics(angles.as_array(), return_transforms)
        .map_err(PyValueError::new_err)?;

    let pos_py = positions.into_pyarray(py);
    if let Some(tf) = transforms {
        let tf_py = tf.into_pyarray(py);
        Ok((pos_py, tf_py).into_pyobject(py)?.into_any().unbind())
    } else {
        Ok(pos_py.into_any().unbind())
    }
}

#[pymodule]
fn ferro_kin(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(forward_kinematics, m)?)?;
    Ok(())
}
