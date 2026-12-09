pub mod fk;
pub mod math;

use pyo3::prelude::*;

#[pymodule]
fn ferro_kin(_m: &Bound<'_, PyModule>) -> PyResult<()> {
    Ok(())
}
