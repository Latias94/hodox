use crate::CookError;
use hodox::math::orient2d_i128;
use verim::DVec2;

/// Preserve authoritative coordinates unless a compact grid is explicitly requested.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum QuantizationPolicy {
    /// Retain the source binary64 values exactly.
    #[default]
    Preserve,
    /// Round offsets from the tile origin to unsigned 16-bit cells.
    CompactU16 {
        /// Tile-local origin.
        origin: [f64; 2],
        /// Positive grid spacing in source units.
        step: f64,
    },
}

/// Property lost by an attempted compact encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuantizationLoss {
    /// A rounded coordinate falls outside the representable grid.
    OutOfRange,
    /// Vertices became collinear.
    AreaCollapse,
    /// Orientation reversed.
    WindingFlip,
    /// A protected opening no longer meets its minimum width.
    NarrowPassage,
}

/// Clearance witness between two boundary points.
#[derive(Debug, Clone, Copy)]
pub struct ProtectedPassage {
    /// Opposing boundary points.
    pub ends: [[f64; 2]; 2],
    /// Required separation in source units.
    pub minimum_width: f64,
}

// The normalized input is nonnegative and bounded before integer conversion.
fn cell(v: f64) -> Result<i64, CookError> {
    if !(0.0..=65535.0).contains(&v) {
        return Err(CookError::QuantizationLoss(QuantizationLoss::OutOfRange));
    }
    let base = v as i64;
    let fraction = v - base as f64;
    Ok(base + i64::from(fraction > 0.5 || (fraction == 0.5 && base % 2 == 1)))
}

fn width([a, b]: [[f64; 2]; 2]) -> f64 {
    DVec2::new(a[0] - b[0], a[1] - b[1]).length()
}

/// Check a triangle and clearance witnesses. Return the actual decoded coordinates.
pub fn validate_quantization_2d(
    triangle: [[f64; 2]; 3],
    passages: &[ProtectedPassage],
    policy: QuantizationPolicy,
) -> Result<[[f64; 2]; 3], CookError> {
    let [a, b, c] = triangle;
    if !triangle.iter().flatten().all(|x| x.is_finite()) {
        return Err(CookError::InvalidGeometry);
    }
    let signed = crate::orient_2d(triangle);
    if !signed.is_finite() || signed == 0.0 {
        return Err(CookError::InvalidGeometry);
    }
    for p in passages {
        if !p.minimum_width.is_finite()
            || p.minimum_width <= 0.0
            || !width(p.ends).is_finite()
            || width(p.ends) < p.minimum_width
        {
            return Err(CookError::InvalidGeometry);
        }
    }
    let QuantizationPolicy::CompactU16 { origin, step } = policy else {
        return Ok(triangle);
    };
    if !step.is_finite() || step <= 0.0 || !origin.iter().all(|v| v.is_finite()) {
        return Err(CookError::InvalidGeometry);
    }
    let grid = |p: [f64; 2]| -> Result<[i64; 2], CookError> {
        Ok([
            cell((p[0] - origin[0]) / step)?,
            cell((p[1] - origin[1]) / step)?,
        ])
    };
    let decode = |p: [i64; 2]| {
        [
            origin[0] + p[0] as f64 * step,
            origin[1] + p[1] as f64 * step,
        ]
    };
    let cells = [grid(a)?, grid(b)?, grid(c)?];
    let area = orient2d_i128(cells[0], cells[1], cells[2]).ok_or(CookError::InvalidGeometry)?;
    let result = cells.map(decode);
    if !result.iter().flatten().all(|x| x.is_finite()) {
        return Err(CookError::InvalidGeometry);
    }
    let decoded = crate::orient_2d(result);
    if !decoded.is_finite() {
        return Err(CookError::InvalidGeometry);
    }
    if area == 0 || decoded == 0.0 {
        return Err(CookError::QuantizationLoss(QuantizationLoss::AreaCollapse));
    }
    if (area > 0) != (signed > 0.0) || (decoded > 0.0) != (signed > 0.0) {
        return Err(CookError::QuantizationLoss(QuantizationLoss::WindingFlip));
    }
    for p in passages {
        let w = width([decode(grid(p.ends[0])?), decode(grid(p.ends[1])?)]);
        if !w.is_finite() || w < p.minimum_width {
            return Err(CookError::QuantizationLoss(QuantizationLoss::NarrowPassage));
        }
    }
    Ok(result)
}
