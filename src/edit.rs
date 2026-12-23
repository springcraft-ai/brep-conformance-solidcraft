//! The edits SolidCraft makes in one call each, beside the ones `main.rs` drives: from solidcore
//! itself (any affine map, a boolean of many, a face delete) and from its modelling layer
//! (offsets, shells, chamfers, set-back rounds, face offsets and moves, drafts and splits).

use brep_protocol::{Op, Refusal, model};
use solidcore::blend::feature_executive::{RebuildBrepType, defeature_and_rebuild};
use solidcore::boolean::api_brep::merge_breps;
use solidcore::geom::a_object::BooleanOperation;
use solidcore::topology::brep::mirror::transform_matrix;
use solidcore::{Brep, EdgeId, Kernel, VertexId};
use solidcore_ops::split::{Tool, split_body};
use solidcore_ops::{Blend, BlendOptions, ChamferSecond, Corners, SetBack};
use solidcore_record::Vec3 as RecordVec3;
use solidcore_record::brep::Surface;

use crate::record::{Bridged, body_brep, boundary_err, brep_of, bridged, ops_err, record_of};
use crate::{edges_at, err, faces_at};

/// `b` mapped by `p ↦ M·p + t`, the rows of `m` being `[M | t]`. solidcore's matrix maps row
/// vectors, `p·A + t` with `t` its fourth row, so `A` is `M` transposed.
pub fn affine(k: &mut Kernel, b: &mut Brep, m: &[[f64; 4]; 3]) -> Result<(), Refusal> {
    let mut a = [[0.0; 4]; 4];
    for (i, row) in a.iter_mut().take(3).enumerate() {
        for (j, x) in row.iter_mut().take(3).enumerate() {
            *x = m[j][i];
        }
    }
    a[3] = [m[0][3], m[1][3], m[2][3], 1.0];
    transform_matrix(k, b, &a, true).map_err(err)
}

/// The boolean `op` of every B-rep in one call. solidcore folds the list from its last B-rep to
/// its first, so a difference's target goes last.
pub fn merged(k: &mut Kernel, mut breps: Vec<Brep>, op: Op) -> Result<Brep, Refusal> {
    let operation = match op {
        Op::Union => BooleanOperation::Union,
        Op::Intersection => BooleanOperation::Intersection,
        Op::Difference => BooleanOperation::Difference,
    };
    merge_breps(k, &mut breps, operation).map_err(err)
}

/// `b` with the faces the points lie on taken out as one feature, the hole closed by extending
/// the surfaces round it.
pub fn delete_faces(k: &mut Kernel, b: &mut Brep, at: &[model::Vec3]) -> Result<(), Refusal> {
    let faces = faces_at(k, b, at)?;
    let rebuild = RebuildBrepType::ExtendSurface;
    defeature_and_rebuild(k, b, &faces, rebuild, RebuildBrepType::None).map_err(err)?;
    Ok(())
}

/// The edges the points lie on bevelled, each back `sizes[i]` along both faces, in one blend. At
/// one size, the edges are the kernel's tangent chain of the named ones. At several, they are the
/// named ones alone: the chain does not say which named edge each of its edges continues.
pub fn chamfer(
    k: &mut Kernel,
    b: Brep,
    at: &[model::Vec3],
    sizes: &[f64],
) -> Result<Brep, Refusal> {
    let edges = edges_at(k, &b, at)?;
    let br = bridged(k, b)?;
    let edges = br.edges(&edges)?;
    if sizes.iter().all(|&x| x == sizes[0]) {
        let chain = br.chain(&edges)?;
        return blend(k, br, Blend::Chamfer, &chain, &sizes[..1], &[]);
    }
    blend(k, br, Blend::Chamfer, &edges, sizes, &[])
}

/// The edge `edge` lies on bevelled `d1` back along the face `face` lies on and `d2` along the
/// other.
pub fn chamfer_two(
    k: &mut Kernel,
    mut b: Brep,
    edge: model::Vec3,
    face: model::Vec3,
    d1: f64,
    d2: f64,
) -> Result<Brep, Refusal> {
    let e = edges_at(k, &b, &[edge])?;
    let f = faces_at(k, &mut b, &[face])?;
    let br = bridged(k, b)?;
    let (e, f) = (br.edges(&e)?, br.faces(&f)?);
    let second = ChamferSecond::Distance(d2);
    solidcore_ops::chamfer_sides_ordered(&br.body, &br.body_order, &e, &f, d1, second)
        .map_err(ops_err)?;
    br.into_brep(k)
}

/// The edges the points lie on rounded by `radius`, the rounds stopping `setback` short of each
/// vertex where three or more of them meet, its corner filled by the kernel. Without such a
/// vertex it is a plain round.
pub fn fillet_setback(
    k: &mut Kernel,
    b: Brep,
    at: &[model::Vec3],
    radius: f64,
    setback: f64,
) -> Result<Brep, Refusal> {
    let (edges, corners) = corners_at(k, &b, at)?;
    let br = bridged(k, b)?;
    let edges = br.edges(&edges)?;
    let setbacks: Vec<SetBack> = br
        .vertices(&corners)?
        .into_iter()
        .map(|vertex| SetBack {
            vertex,
            distance: setback,
        })
        .collect();
    blend(k, br, Blend::Round, &edges, &[radius], &setbacks)
}

/// The edges the points lie on, each once, and the vertices where three or more of them meet.
fn corners_at(
    k: &Kernel,
    b: &Brep,
    at: &[model::Vec3],
) -> Result<(Vec<EdgeId>, Vec<VertexId>), Refusal> {
    let mut edges = edges_at(k, b, at)?;
    edges.sort_unstable();
    edges.dedup();
    let mut ends: Vec<VertexId> = Vec::new();
    for &e in &edges {
        ends.extend(solidcore::query::edge::edge_vertices(b, e).map_err(err)?);
    }
    let mut corners: Vec<VertexId> = Vec::new();
    for v in &ends {
        if !corners.contains(v) && ends.iter().filter(|w| *w == v).count() >= 3 {
            corners.push(*v);
        }
    }
    Ok((edges, corners))
}

/// The edges the points lie on rounded curvature-continuously, each taking off what a round of
/// `radius` does, the rounds stopping `setback` short of each vertex where three or more of them
/// meet, its corner filled curvature-continuously. It is SolidCraft's kernel boundary's call,
/// which names edges and corners by points.
pub fn fillet_setback_g2(
    k: &mut Kernel,
    mut b: Brep,
    at: &[model::Vec3],
    radius: f64,
    setback: f64,
) -> Result<Brep, Refusal> {
    // The boundary takes the nearest edge however far off, so a point on no edge is refused here.
    let (_, corners) = corners_at(k, &b, at)?;
    let setbacks = corners
        .iter()
        .map(|&v| {
            let p = solidcore::topology::vertex::point(&b, v).map_err(err)?;
            Ok((RecordVec3::new(p.x, p.y, p.z), setback))
        })
        .collect::<Result<Vec<_>, Refusal>>()?;
    let points: Vec<_> = at
        .iter()
        .map(|p| RecordVec3::new(p[0], p[1], p[2]))
        .collect();
    let (record, _) = record_of(k, &mut b)?;
    let body = solidcraft_kernel::Body::from_record(record).map_err(boundary_err)?;
    let rounded = solidcraft_kernel::fillet_g2_with_g2_corners(&body, &points, radius, &setbacks)
        .map_err(boundary_err)?;
    let record = solidcraft_kernel::brep_record(&rounded).map_err(boundary_err)?;
    brep_of(k, &record)
}

fn blend(
    k: &mut Kernel,
    br: Bridged,
    kind: Blend,
    edges: &[usize],
    sizes: &[f64],
    setbacks: &[SetBack],
) -> Result<Brep, Refusal> {
    let options = BlendOptions::default();
    let (body, order) = (&br.body, &br.body_order);
    solidcore_ops::blend::blend_ordered(
        body,
        order,
        kind,
        edges,
        sizes,
        setbacks,
        Corners::Filled,
        options,
    )
    .map_err(ops_err)?;
    br.into_brep(k)
}

/// `b` with every face moved `distance` along its outward normal, the outside edges rounded by a
/// grown solid.
pub fn offset(k: &mut Kernel, b: Brep, distance: f64) -> Result<Brep, Refusal> {
    let br = bridged(k, b)?;
    solidcore_ops::offset::offset_solid(&br.body, distance, true).map_err(ops_err)?;
    br.into_brep(k)
}

/// `b` hollowed to a wall of `thickness` inside its faces, open at the faces the points lie on.
pub fn shell(
    k: &mut Kernel,
    mut b: Brep,
    open: &[model::Vec3],
    thickness: f64,
) -> Result<Brep, Refusal> {
    let faces = faces_at(k, &mut b, open)?;
    let br = bridged(k, b)?;
    let faces = br.faces(&faces)?;
    solidcore_ops::offset::shell(&br.body, &br.body_order, &faces, -thickness).map_err(ops_err)?;
    br.into_brep(k)
}

/// The faces the points lie on moved `distance` along their outward normals, the faces round
/// them extended or trimmed to meet them.
pub fn offset_faces(
    k: &mut Kernel,
    mut b: Brep,
    at: &[model::Vec3],
    distance: f64,
) -> Result<Brep, Refusal> {
    let faces = faces_at(k, &mut b, at)?;
    let br = bridged(k, b)?;
    let faces = br.faces(&faces)?;
    solidcore_ops::offset_faces(&br.body, &br.body_order, &faces, distance).map_err(ops_err)?;
    br.into_brep(k)
}

/// The face the point lies on moved rigidly by the rows `[R | t]`, the faces round it extended
/// or trimmed to meet it. The modelling layer's face move takes one face and its turn as an axis
/// through the origin and an angle, so `R` is put in that form by way of its unit quaternion
/// (Shepperd's method: S. W. Shepperd, "Quaternion from rotation matrix", J. Guidance and
/// Control 1(3), 1978), which reads the largest of its four squared components and no threshold.
pub fn move_face(
    k: &mut Kernel,
    mut b: Brep,
    at: model::Vec3,
    m: &[[f64; 4]; 3],
) -> Result<Brep, Refusal> {
    let (axis, angle) = axis_angle(m)?;
    let faces = faces_at(k, &mut b, &[at])?;
    let br = bridged(k, b)?;
    let face = br.faces(&faces)?[0];
    let translate = [m[0][3], m[1][3], m[2][3]];
    let (body, order) = (&br.body, &br.body_order);
    solidcore_ops::offset::transform_face(body, order, face, translate, [0.0; 3], axis, angle)
        .map_err(ops_err)?;
    br.into_brep(k)
}

/// The axis and angle of the rotation whose matrix is the left 3×3 of `m`; the z axis and no
/// angle for the identity. A matrix that turns space inside out is no rotation.
fn axis_angle(m: &[[f64; 4]; 3]) -> Result<([f64; 3], f64), Refusal> {
    let r = |i: usize, j: usize| m[i][j];
    let det = r(0, 0) * (r(1, 1) * r(2, 2) - r(1, 2) * r(2, 1))
        - r(0, 1) * (r(1, 0) * r(2, 2) - r(1, 2) * r(2, 0))
        + r(0, 2) * (r(1, 0) * r(2, 1) - r(1, 1) * r(2, 0));
    if det <= 0.0 || !crate::scaled_orthogonal(m, 1.0) {
        return Err(Refusal::invalid("the matrix is not a rotation"));
    }
    // 4·w², 4·x², 4·y², 4·z² from the diagonal; the largest gives the others by the off-diagonal.
    let trace = r(0, 0) + r(1, 1) + r(2, 2);
    let squares = [
        1.0 + trace,
        1.0 + r(0, 0) - r(1, 1) - r(2, 2),
        1.0 - r(0, 0) + r(1, 1) - r(2, 2),
        1.0 - r(0, 0) - r(1, 1) + r(2, 2),
    ];
    let mut big = 0;
    for i in 1..4 {
        if squares[i] > squares[big] {
            big = i;
        }
    }
    let s = 2.0 * (squares[big] / 4.0).sqrt();
    let (w, x, y, z) = match big {
        0 => (
            s / 2.0,
            (r(2, 1) - r(1, 2)) / (2.0 * s),
            (r(0, 2) - r(2, 0)) / (2.0 * s),
            (r(1, 0) - r(0, 1)) / (2.0 * s),
        ),
        1 => (
            (r(2, 1) - r(1, 2)) / (2.0 * s),
            s / 2.0,
            (r(0, 1) + r(1, 0)) / (2.0 * s),
            (r(0, 2) + r(2, 0)) / (2.0 * s),
        ),
        2 => (
            (r(0, 2) - r(2, 0)) / (2.0 * s),
            (r(0, 1) + r(1, 0)) / (2.0 * s),
            s / 2.0,
            (r(1, 2) + r(2, 1)) / (2.0 * s),
        ),
        _ => (
            (r(1, 0) - r(0, 1)) / (2.0 * s),
            (r(0, 2) + r(2, 0)) / (2.0 * s),
            (r(1, 2) + r(2, 1)) / (2.0 * s),
            s / 2.0,
        ),
    };
    let sin = (x * x + y * y + z * z).sqrt();
    if sin == 0.0 {
        return Ok(([0.0, 0.0, 1.0], 0.0));
    }
    Ok(([x / sin, y / sin, z / sin], 2.0 * sin.atan2(w)))
}

/// The faces the points lie on tilted by `angle` about where they meet the plane through
/// `origin` square to `pull`.
pub fn draft(
    k: &mut Kernel,
    mut b: Brep,
    at: &[model::Vec3],
    origin: model::Vec3,
    pull: model::Vec3,
    angle: f64,
) -> Result<Brep, Refusal> {
    let faces = faces_at(k, &mut b, at)?;
    let br = bridged(k, b)?;
    let faces = br.faces(&faces)?;
    let (body, order) = (&br.body, &br.body_order);
    solidcore_ops::draft(body, order, &faces, origin, pull, pull, angle).map_err(ops_err)?;
    br.into_brep(k)
}

/// The part of `b` on the side of the plane through `origin` square to `normal` the normal
/// points to (`front`), or the part on the other side. The plane's tool covers `reach` mm about
/// `origin`, as far as the body extends.
pub fn split(
    k: &mut Kernel,
    b: Brep,
    origin: model::Vec3,
    normal: model::Vec3,
    reach: f64,
    front: bool,
) -> Result<Brep, Refusal> {
    let n = solidcore::Vec3::new(normal[0], normal[1], normal[2]);
    let n = n * (1.0 / n.length());
    let hint = if n.x.abs() < 0.9 {
        solidcore::Vec3::new(1.0, 0.0, 0.0)
    } else {
        solidcore::Vec3::new(0.0, 1.0, 0.0)
    };
    let u = hint.cross(n);
    let u = u * (1.0 / u.length());
    let v = n.cross(u);
    let tool = Tool {
        surface: Surface::Plane {
            origin,
            u_axis: [u.x, u.y, u.z],
            v_axis: [v.x, v.y, v.z],
        },
        domain: [[-reach, reach], [-reach, reach]],
    };
    let br = bridged(k, b)?;
    let Some((behind, ahead)) = split_body(&br.body, &tool).map_err(ops_err)? else {
        return Err(Refusal::failed(
            "the split leaves a side empty, or the plane only nicks the body",
        ));
    };
    body_brep(k, if front { &ahead } else { &behind })
}
