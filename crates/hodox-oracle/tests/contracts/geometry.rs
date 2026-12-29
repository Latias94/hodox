use hodox::{
    identity::{AgentProfile, SurfaceSheetId},
    math::*,
    seam::*,
};
use hodox_cook::{
    CookError, ProtectedPassage, QuantizationLoss, QuantizationPolicy, validate_quantization_2d,
};
use hodox_oracle::exact::*;

fn point(x: i128, y: i128) -> Point {
    [x.into(), y.into()]
}

fn q(n: i128, d: i128) -> BigRational {
    BigRational::new(n.into(), d.into()).unwrap()
}
const GRID: QuantizationPolicy = QuantizationPolicy::CompactU16 {
    origin: [0.0; 2],
    step: 1.0,
};

#[test]
fn p0_1a_rounding_flips_winding() {
    let a = point(0, 0);
    let exact = orient2d_exact(&a, &[q(3, 10), q(6, 10)], &[q(6, 10), q(14, 10)]);
    assert_eq!(exact, q(3, 50));
    assert_eq!(exact.sign(), 1);
    assert_eq!(orient2d_exact(&a, &point(0, 1), &point(1, 1)), q(-1, 1));
    assert_eq!(
        validate_quantization_2d([[0., 0.], [0.3, 0.6], [0.6, 1.4]], &[], GRID),
        Err(CookError::QuantizationLoss(QuantizationLoss::WindingFlip))
    );
}

#[test]
fn p0_1b_thin_triangle_survives_authoritative_storage() {
    let tiny = q(1, 10_i128.pow(20));
    let area = orient2d_exact(&point(0, 0), &[tiny.clone(), 0.into()], &point(1, 1));
    assert_eq!(area, tiny);
    assert_eq!(area.sign(), 1);
    let source = [[0., 0.], [1e-20, 0.], [1., 1.]];
    let decoded = validate_quantization_2d(source, &[], QuantizationPolicy::Preserve).unwrap();
    assert_eq!(
        decoded.map(|p| p.map(f64::to_bits)),
        source.map(|p| p.map(f64::to_bits))
    );
    assert_eq!(
        validate_quantization_2d(source, &[], GRID),
        Err(CookError::QuantizationLoss(QuantizationLoss::AreaCollapse))
    );
}

#[test]
fn protected_passage_requires_clearance_after_decoding() {
    let triangle = [[0., 0.], [3., 0.], [0., 3.]];
    let passage = ProtectedPassage {
        ends: [[1.6, 1.], [2.4, 1.]],
        minimum_width: 0.75,
    };
    assert_eq!(
        validate_quantization_2d(triangle, &[passage], GRID),
        Err(CookError::QuantizationLoss(QuantizationLoss::NarrowPassage))
    );
    assert_eq!(validate_quantization_2d(triangle, &[], GRID), Ok(triangle));
    assert_eq!(
        validate_quantization_2d(triangle, &[passage], QuantizationPolicy::Preserve),
        Ok(triangle)
    );
}

fn flat() -> SeamHeightProfile {
    SeamHeightProfile::new(vec![(0., 0.), (1., 0.)]).unwrap()
}

fn border() -> CanonicalSeam {
    CanonicalSeam {
        border: 10,
        sheet: SurfaceSheetId(5),
        interval: [0., 1.],
        provenance: SeamProvenance::None,
        outgoing: flat(),
        incoming: flat(),
    }
}

fn profile() -> AgentProfile {
    AgentProfile::new(2., 2., 0.5, 0.7).unwrap()
}

#[test]
fn p0_1c_midpoint_has_one_owner_and_walls_stay_walls() {
    let s = 65535.0;
    let midpoint = verim::round_rne_f32(s / 2.0);
    assert_eq!((midpoint, s - midpoint), (32768., 32767.));
    let mut seam = border();
    assert!(!seam.admits(profile()));
    for evidence in [
        SeamProvenance::ContinuousSourceFace(1),
        SeamProvenance::SharedSourceEdge(2),
        SeamProvenance::ExplicitBorderContract(3),
    ] {
        seam.provenance = evidence;
        assert!(seam.admits(profile()));
    }
}

#[test]
fn p0_2_incircle_exceeds_u128_even_after_reduction() {
    let s = 65535;
    let a = point(0, 0);
    let b = point(s, 0);
    let c = point(0, s);
    let p = segment_intersection_exact(&a, &point(s, s - 1), &c, &point(s - 2, 0)).unwrap();
    let value = incircle_exact(&a, &b, &c, &p);
    assert_eq!(
        value.numerator(),
        &BigInt::decimal("680450511550381989309926391069937631250").unwrap()
    );
    assert_eq!(value.denominator(), &BigInt::from(73779095326196367409));
    assert_eq!(value.numerator().bits(), 129);
    assert!(*value.numerator() > BigInt::decimal(&u128::MAX.to_string()).unwrap());
    assert_eq!(incircle_exact(&c, &b, &a, &p).sign(), -1);
    assert_eq!(incircle_exact(&a, &b, &c, &a).sign(), 0);
}

#[test]
fn exact_arithmetic_normalizes_sign_carries_and_zero() {
    assert_eq!(q(-6, -8), q(3, 4));
    assert_eq!(q(0, -71), 0.into());
    assert_eq!(&q(-3, 4) + &q(3, 4), 0.into());
    assert_eq!(&q(1, 3) - &q(2, 3), q(-1, 3));
    assert!(BigRational::new(1.into(), 0.into()).is_none());
    let n = BigInt::decimal("340282366920938463463374607431768211456").unwrap();
    let one = BigInt::from(1);
    assert_eq!(&(&n - &one) * &(&n + &one), &(&n * &n) - &one);
    assert_eq!(&BigInt::from(i128::MIN) * &BigInt::from(-2), n);
    assert!(
        segment_intersection_exact(&point(0, 0), &point(1, 1), &point(0, 1), &point(1, 2))
            .is_none()
    );
    assert!(
        segment_intersection_exact(&point(0, 0), &point(1, 0), &point(2, -1), &point(2, 1))
            .is_none()
    );
}

#[test]
fn p0_3_wall_tip_splits_a_portal_into_two_feasible_intervals() {
    // Squared clearance is (x - 6)^2 + 1 - 4. Its two roots are 6 +/- sqrt(3).
    // Exact rational brackets enclose each root on a monotone half of [0, 12].
    let clearance = |x: BigRational| {
        let dx = &x - &6.into();
        &(&(&dx * &dx) + &1.into()) - &4.into()
    };
    assert_eq!(clearance(6.into()), (-3).into());
    for direction in [-1, 1] {
        for (offset, sign) in [(q(1732, 1000), -1), (q(1733, 1000), 1), (6.into(), 1)] {
            let x = &BigRational::from(6) + &(&BigRational::from(direction) * &offset);
            assert_eq!(clearance(x).sign(), sign);
        }
    }
}

#[test]
fn p0_3_check_interior_knots_on_both_sides_and_reversed_spans() {
    let mut seam = border();
    seam.provenance = SeamProvenance::SharedSourceEdge(1);
    seam.incoming = SeamHeightProfile::new(vec![(0., 0.), (0.5, 2.), (1., 0.)]).unwrap();
    assert_eq!(
        seam.outgoing.delta_bounds(&seam.incoming, [0., 1.]),
        Some([0., 2.])
    );
    let spans = [[0., 0.125], [0.875, 1.]];
    assert_eq!(seam.admissible_intervals(profile(), false), spans);
    core::mem::swap(&mut seam.incoming, &mut seam.outgoing);
    seam.interval = [1., 0.];
    assert_eq!(seam.admissible_intervals(profile(), true), spans);
    seam.interval = [0.125, 0.];
    assert!(seam.admits(profile()));
    seam.interval = [1., 1.];
    assert!(!seam.admits(profile()));
    assert!(SeamHeightProfile::new(vec![(0., 0.), (0., 2.), (1., 0.)]).is_none());
    assert!(SeamHeightProfile::new(vec![(0., 0.), (1., f64::NAN)]).is_none());
}

#[test]
fn scalar_contracts_preserve_finite_detail_and_detect_overflow() {
    assert_eq!(canonicalize_f32(-0.0).to_bits(), 0);
    assert_eq!(canonicalize_f64(-0.0).to_bits(), 0);
    assert!(is_canonical_finite_f32(1e-30));
    assert!(!is_canonical_finite_f32(-0.0));
    assert_eq!(canonicalize_f64(1e-20), 1e-20);
    assert!(!is_canonical_finite_f64(f64::INFINITY));
    assert_eq!(
        canonicalize_f32(f32::from_bits(0xffc000ab)).to_bits(),
        f32::NAN.to_bits()
    );
    assert_eq!(sqrt_f32(4.), 2.);
    assert_eq!(sqrt_f64(9.), 3.);
    assert_eq!(orient2d_i128([0, 0], [1, 1], [0, 2]), Some(2));
    assert_eq!(
        orient2d_i128([i64::MIN; 2], [i64::MAX, i64::MIN], [i64::MIN, i64::MAX]),
        None
    );
    for i in 0..4 {
        let bads: &[f64] = if i == 2 {
            &[-1., -f64::MIN_POSITIVE, f64::NAN, f64::INFINITY]
        } else {
            &[0., -1., f64::NAN, f64::INFINITY]
        };
        for &bad in bads {
            let mut v = [1.; 4];
            v[i] = bad;
            assert!(AgentProfile::new(v[0], v[1], v[2], v[3]).is_none());
        }
    }
    let flat = AgentProfile::new(0.35, 1.8, -0.0, 0.5).unwrap();
    assert_eq!(flat.max_climb().to_bits(), 0.0_f64.to_bits());
}

#[test]
fn offline_adapters_expose_both_source_formats() {
    use hodox_bake::{Bake3dSettings, RawSurface2d, RawSurface3d};
    assert!(RawSurface2d::default().holes.is_empty());
    assert!(RawSurface3d::default().triangles.is_empty());
    assert!(Bake3dSettings::default().builder.agent_radius > 0.0);
}

#[test]
fn exact_band_intersections_match_all_canonical_spans() {
    // Independent knots produce deltas 0, 1, 0, -1, 0. The central
    // interval straddles a knot and must remain a single arrival.
    let mut seam = border();
    seam.provenance = SeamProvenance::SharedSourceEdge(1);
    seam.incoming =
        SeamHeightProfile::new(vec![(0., 0.), (0.25, 1.), (0.5, 0.), (1., 0.)]).unwrap();
    seam.outgoing =
        SeamHeightProfile::new(vec![(0., 0.), (0.5, 0.), (0.75, 1.), (1., 0.)]).unwrap();
    let points = [
        [0.into(), 0.into()],
        [q(1, 4), 1.into()],
        [q(1, 2), 0.into()],
        [q(3, 4), (-1).into()],
        [1.into(), 0.into()],
    ];
    let mut expected = vec![BigRational::from(0)];
    for edge in points.windows(2) {
        for limit in [q(-1, 2), q(1, 2)] {
            if let Some([t, _]) = segment_intersection_exact(
                &edge[0],
                &edge[1],
                &[0.into(), limit.clone()],
                &[1.into(), limit],
            ) {
                expected.push(t);
            }
        }
    }
    expected.push(1.into());
    assert_eq!(expected.len(), 6);
    for reverse in [false, true] {
        let actual: Vec<_> = seam
            .admissible_intervals(profile(), reverse)
            .into_iter()
            .flatten()
            .map(|v| BigRational::from_f64(v).unwrap())
            .collect();
        assert_eq!(actual, expected);
    }
    seam.outgoing = flat();
    seam.incoming = SeamHeightProfile::new(vec![(0., -1.), (1., 1.)]).unwrap();
    assert_eq!(seam.admissible_intervals(profile(), false), [[0.25, 0.75]]);
}
