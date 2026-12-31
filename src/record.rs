//! The kernel's B-rep as SolidCraft's other layers take it: the portable record, and the modelling
//! layer's body built from that record. A conversion copies the geometry, and adds to the B-rep
//! the UV trims that the record needs.

use brep_protocol::Refusal;
use solidcore::{Brep, EdgeId, FaceId, Kernel, VertexId};
use solidcore_convert::brep::{Order, to_kernel_body, to_record};
use solidcore_ops::Body;
use solidcore_record::brep::Brep as Record;

pub fn convert_err(e: solidcore_convert::brep::Unsupported) -> Refusal {
    Refusal::failed(format!("the record conversion refused the body: {e}"))
}

pub fn ops_err(e: solidcore_ops::Error) -> Refusal {
    use solidcore_ops::{Error, error::Remedy};
    match e {
        Error::Argument | Error::Refused { .. } => Refusal::invalid(e.to_string()),
        _ if matches!(e.remedy(), Some(Remedy::Unsupported)) => Refusal::unsupported(e.to_string()),
        _ => Refusal::failed(format!("{e:?}")),
    }
}

/// The kernel boundary's error. It says that it has not built a case only in its words.
pub fn boundary_err(e: solidcraft_kernel::KernelError) -> Refusal {
    use solidcraft_kernel::KernelError as E;
    let said = e.to_string();
    if said.contains("not supported yet") && !matches!(e, E::TooLarge(_)) {
        return Refusal::unsupported(said);
    }
    match e {
        E::Invalid(_) | E::ProfileCrossesAxis { .. } => Refusal::invalid(said),
        _ => Refusal::failed(said),
    }
}

/// The record of `b`, with which of its faces, edges and vertices each record index is.
/// The conversion adds the trims the record needs to `b`, so `b` is a build of its own.
pub fn record_of(k: &mut Kernel, b: &mut Brep) -> Result<(Record, Order), Refusal> {
    to_record(k, b).map_err(convert_err)
}

/// The kernel's body built from `record`, as it is.
pub fn brep_of(k: &mut Kernel, record: &Record) -> Result<Brep, Refusal> {
    to_kernel_body(k, record, true).map_err(convert_err)
}

/// `b` as the modelling layer's body. `order` indexes `b`'s entities by record index, and
/// `body_order` indexes the body's: the modelling calls take record indices with the latter.
pub struct Bridged {
    pub body: Body,
    pub order: Order,
    pub body_order: Order,
}

pub fn bridged(k: &mut Kernel, mut b: Brep) -> Result<Bridged, Refusal> {
    bridge(k, &mut b)
}

/// [`Bridged::chain`] of `b`'s edges `edges`, as `b`'s own edges. `b` gains the record's trims.
pub fn chain(k: &mut Kernel, b: &mut Brep, edges: &[EdgeId]) -> Result<Vec<EdgeId>, Refusal> {
    let br = bridge(k, b)?;
    let chain = br.chain(&br.edges(edges)?)?;
    Ok(chain.into_iter().map(|i| br.order.edges[i]).collect())
}

fn bridge(k: &mut Kernel, b: &mut Brep) -> Result<Bridged, Refusal> {
    let (record, order) = record_of(k, b)?;
    let (body, body_order) = Body::from_record(&record, true).map_err(ops_err)?;
    Ok(Bridged {
        body,
        order,
        body_order,
    })
}

/// The protocol's default `chain_angle`, 5°.
const CHAIN_ANGLE: f64 = std::f64::consts::PI / 36.0;

impl Bridged {
    /// The kernel's tangent chain of `edges` at the protocol's `chain_angle`, as it returns it:
    /// the edges, then every edge that continues one of them. All are record indices.
    pub fn chain(&self, edges: &[usize]) -> Result<Vec<usize>, Refusal> {
        let order = Some(&self.body_order);
        solidcore_ops::tangent_chain(&self.body, order, edges, &[], CHAIN_ANGLE)
            .map(|chain| chain.members)
            .map_err(ops_err)
    }

    pub fn faces(&self, ids: &[FaceId]) -> Result<Vec<usize>, Refusal> {
        ids.iter().map(|f| index(&self.order.faces, f)).collect()
    }

    pub fn edges(&self, ids: &[EdgeId]) -> Result<Vec<usize>, Refusal> {
        ids.iter().map(|e| index(&self.order.edges, e)).collect()
    }

    pub fn vertices(&self, ids: &[VertexId]) -> Result<Vec<usize>, Refusal> {
        ids.iter().map(|v| index(&self.order.vertices, v)).collect()
    }

    /// The body as the kernel's B-rep again, after the modelling layer changed it.
    pub fn into_brep(self, k: &mut Kernel) -> Result<Brep, Refusal> {
        body_brep(k, &self.body)
    }
}

pub fn body_brep(k: &mut Kernel, body: &Body) -> Result<Brep, Refusal> {
    let (record, _) = body.to_record().map_err(ops_err)?;
    brep_of(k, &record)
}

fn index<T: PartialEq + std::fmt::Debug>(all: &[T], id: &T) -> Result<usize, Refusal> {
    all.iter()
        .position(|x| x == id)
        .ok_or_else(|| Refusal::failed(format!("{id:?} is not in the body's record")))
}
