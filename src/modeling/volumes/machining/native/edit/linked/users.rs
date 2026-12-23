//! Discover only native user lengths upstream of the selected XY distances.
use super::*;

#[derive(Serialize, Deserialize, JsonSchema, Clone, PartialEq, Debug)]
#[serde(deny_unknown_fields)]
pub(in super::super) struct UserParameter {
    /// Exact parameter name in the owning assembly.
    pub name: String,
    /// Current nominal length in millimetres, including for computed values.
    pub value_mm: f64,
    /// Null for an independent literal. Computed lengths retain their native formula.
    pub expression: Option<String>,
}

const MAX_USERS: usize = 64;
const USER_OBJECT: i32 = 50349056; // kUserParameterObject
const USER_TYPE: i32 = 11524; // kUserParameter

// Keep the queue as a visited set. All XY nodes are scanned once at the
// start, including those referenced by an intermediate user parameter.
fn inputs(p: &Obj, pairs: &[xy::Pair], queue: &mut Vec<Obj>) -> Result<bool> {
    let by = p.obj("DrivenBy")?;
    let count = by.int("Count")?;
    ensure!(
        (0..=pairs.len() * 2 + MAX_USERS).contains(&(count as usize)),
        "Unexpected number of native parameter inputs"
    );
    'next: for i in 1..=count {
        let input = by.item(i)?;
        for known in pairs.iter().flat_map(|p| &p.parameters).chain(queue.iter()) {
            if input.same(known)? {
                continue 'next;
            }
        }
        ensure!(queue.len() < MAX_USERS, "Use at most 64 user parameters");
        queue.push(input);
    }
    Ok(count != 0)
}

pub(super) fn gather(c: &Obj, pairs: &[xy::Pair]) -> Result<(Vec<UserParameter>, Vec<Obj>, Value)> {
    let mut queue = vec![];
    for dimension in pairs.iter().flat_map(|p| &p.parameters) {
        inputs(dimension, pairs, &mut queue)?;
    }
    if queue.is_empty() {
        return Ok((vec![], vec![], json!([])));
    }

    let users = c.obj("Parameters")?.obj("UserParameters")?;
    let uom = c.obj("Document")?.obj("UnitsOfMeasure")?;
    let mut sorted = BTreeMap::new();
    let mut index = 0;
    while index < queue.len() {
        let input = &queue[index];
        index += 1;
        let name = input.text("Name")?;
        ensure!(
            expression::valid_name(&name) && !sorted.contains_key(&name),
            "Invalid or duplicate user parameter name {name}"
        );
        let user = users
            .item(name.as_str())
            .with_context(|| format!("Expected an assembly user parameter for {name}"))?;
        ensure!(
            user.same(input)?
                && user.int("Type")? == USER_OBJECT
                && user.int("ParameterType")? == USER_TYPE
                && user.text("Name")? == name,
            "Expected a native user parameter in this assembly for {name}"
        );
        let units = user.text("Units")?;
        uom.call(
            "ConvertUnits",
            vec![1.0.into(), units.as_str().into(), "mm".into()],
        )
        .with_context(|| format!("User parameter {name} must have length units"))?;
        // Inventor stores nominal lengths in cm regardless of display units.
        let value_mm = user.number("Value")? * 10.;
        ensure!(
            value_mm.is_finite() && value_mm > EPS,
            "Expected a positive user length for {name}"
        );
        let expr = user.text("Expression")?;
        let expression = if inputs(&user, pairs, &mut queue)? {
            ensure!(!expr.trim().is_empty(), "Missing formula for {name}");
            Some(expr)
        } else {
            ensure!(xy::literal(&expr), "Expected a literal length for {name}");
            None
        };

        // The reference survives writes to an independent driving value.
        let identity = json!({
            "name": name, "type": USER_OBJECT, "parameter_type": USER_TYPE,
            "units": units, "key": live::key(&user)?, "expression": expression
        });
        let data = UserParameter {
            name: name.clone(),
            value_mm,
            expression,
        };
        sorted.insert(name, (data, user, identity));
    }
    let mut values = vec![];
    let mut objects = vec![];
    let mut identities = vec![];
    for (data, user, identity) in sorted.into_values() {
        values.push(data);
        objects.push(user);
        identities.push(identity);
    }
    Ok((values, objects, Value::Array(identities)))
}
