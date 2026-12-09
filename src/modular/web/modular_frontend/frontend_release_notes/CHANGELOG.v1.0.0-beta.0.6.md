# v1.0.0-beta.0.6
**Full Changelog**: https://github.com/ADVRHumanoids/modular_frontend/compare/v1.0.0-beta.0.5...v1.0.0-beta.0.6

### Joint sliders
- Refresh the slider list when the cached joint map changes.
- Clear stale joint entries when rebuilding the robot joint map.

### Prismatic joints
- Apply the joint origin rotation to the translation axis before moving prismatic joints.

### Tests
- Mock mesh components in URDF loader tests to isolate joint behavior.

Implemented in https://github.com/ADVRHumanoids/modular_frontend/pull/1904.
