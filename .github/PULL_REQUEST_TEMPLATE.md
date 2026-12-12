## Summary
Describe the changes introduced in this pull request and reference any related issues.

## Type of Change
- [ ] Bug fix
- [ ] New feature / Advanced Work enhancement
- [ ] Documentation update
- [ ] Test suite / CI update
- [ ] Refactoring (no functional change)

## Dual-Path & Headless Compatibility Checklist
- [ ] Works with Computer Vision Toolbox & Image Processing Toolbox active (`license('test', 'Video_and_Image_Blockset')`, `license('test', 'Image_Toolbox')`)
- [ ] Works in pure base MATLAB fallback mode (headless `matlab -batch`, no GUI calls required when `ShowUI` is `false`)
- [ ] Preserves the Z=0 paper-plane world coordinate convention (`origin = [0, 0, 0]` bottom-left, `+X` right, `+Y` up, `+Z` toward camera)

## Verification
- Ran `runProject('test')` / `tests/runAllTests.m`:
  - Total tests:
  - Passed / Failed:
- Ran `runProject('demo')` and visually inspected `results/*.png` (if rendering/pipeline changed):

## Screenshots (if applicable)
Attach updated `results/` showcase images if visual output changed.
