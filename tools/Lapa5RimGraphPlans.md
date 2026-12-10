# Installed rim authoring plans — DO NOT REAPPLY

These are records of graph construction, not pending installers or tests:

- `lapa5_rim_geometry_graph_plan.json`: CalculateHeadRimGeometry, installed.
- `lapa5_rim_material_graph_plan.json`: ApplyRimMaterial, installed; later
  SphereCenterLocal publication is in the final editor graph readback.
- `lapa5_rim_publish_graph_plan.json`: PublishHeadRimPose, installed; later
  HeadRig tick prerequisite is in the update plan/final graph readback.
- `lapa5_rim_update_graph_plan.json`: UpdateHeadControls rewiring and prerequisite,
  installed;15 old nodes were subsequently removed by exact GUIDs.

The files describe initial additions, not a complete replay recipe. Final
geometry/update division floors are1e-6, edge/cross guards1e-6, d<=26.999998.
Geometry batch's top-level graph was corrected to EventGraph before it ran.
Current graph GUIDs/code/links and changed saved hashes are recorded in
`Saved/Lapa5RimIntegration_cf4c0d8ce3904a5aaeeaa00114fea5d1/GraphReadback.json`
and `IntegrationInstalled.json`. These graphs have been compiled/saved, NOT
runtime-tested. Reapplication can create duplicate nodes or corrupt wiring.
