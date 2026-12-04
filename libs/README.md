# libs/maven: unreleased ChoreoLib (Commands v3)

ChoreoLib's Commands v3 support (`choreo.commands3`, SleipnirGroup/Choreo#1548, merged 2026-12-02)
is not published to Choreo's maven yet; the official vendordep
(`vendordeps/ChoreoLib2027AlphaCommands3.json`) points at jars that 404 until it is.

These jars are Choreo's own CI build of `main` (Actions run 47400996882, artifact "Systemcore",
version.txt `2027.0.0-alpha-3`). `build.gradle` resolves the `choreo` group from this folder only.

**When Choreo publishes the release:** delete this `libs/` folder and the `exclusiveContent`
block in `build.gradle`, and update the vendordep. No robot code changes.
