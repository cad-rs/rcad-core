//! The SolidCore display tessellation doors for builds that select another
//! kernel. The engine is absent, so these are unreachable through
//! `Body::is_solidcore()`; they keep the neutral `Body::tessellate` match
//! arms compiling.

use crate::display_mesh::{Tessellation, TessellationOptions};

pub(crate) fn tessellate(
    _b: &mut crate::solidcore::Brep,
    _options: &TessellationOptions,
) -> Result<Tessellation, String> {
    unimplemented!("the SolidCore kernel is not compiled in this build")
}

pub(crate) fn edge_line_ranges(
    _b: &crate::solidcore::Brep,
    _options: &TessellationOptions,
) -> Result<std::collections::BTreeMap<usize, std::ops::Range<usize>>, String> {
    unimplemented!("the SolidCore kernel is not compiled in this build")
}
