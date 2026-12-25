// SPDX-License-Identifier: Apache-2.0
//! What the list of robots takes from a description. The build script and the
//! tests both compile this file.

/// The model name, one side brush or two, and whether there is a turret.
/// Panics on a file that is not XML or has no named model.
pub fn read(sdf: &str) -> (String, u8, bool) {
    let document = roxmltree::Document::parse(sdf).expect("XML");
    let model = document
        .root_element()
        .children()
        .find(|n| n.has_tag_name("model"))
        .expect("a model");
    let brushes = ("urn:iot-liberator:sim", "side_brushes");
    (
        model.attribute("name").expect("a model name").into(),
        if model.descendants().any(|n| n.has_tag_name(brushes)) {
            2
        } else {
            1
        },
        model
            .descendants()
            .any(|n| n.has_tag_name("collision") && n.attribute("name") == Some("turret")),
    )
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_commented_tag_is_not_a_part() {
        let sdf = r#"<sdf xmlns:sim="urn:iot-liberator:sim"><!-- <model name="old"> -->
            <model name="one_brush"><link name="chassis"><!-- <collision name="turret"/> --></link>
            <sim:cleaning_mechanisms><!-- <sim:side_brushes/> --><sim:side_brush/></sim:cleaning_mechanisms>
            </model></sdf>"#;
        assert_eq!(super::read(sdf), ("one_brush".into(), 1, false));
    }
}
