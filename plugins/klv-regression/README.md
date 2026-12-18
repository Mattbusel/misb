# Compare KLV encoder output

Check raw MISB ST 0601 KLV streams for metadata loss or invalid packets after a drone video encoder change. Use for pre-release STANAG 4609 telemetry regression testing.

## Claude Code

~~~text
/plugin marketplace add Mattbusel/misb
/plugin install klv-regression@klv-regression-tools
~~~

## Codex

~~~sh
codex plugin marketplace add Mattbusel/misb
~~~

Open the plugin browser with /plugins, install **klv-regression** and start a new session.

## Local and CI usage

Use [the local guide](skills/klv-regression/SKILL.md) for inputs and result interpretation. The CLI runs on your own files. Install the [published executable](https://github.com/Mattbusel/misb/releases/tag/klv-regression-v0.5.2) or build it from this repository. The Linux x64 release has SHA-256 digest

bde647f86946e1b470c40759643a0c01281af33f3635bf904af48daf233f188e

For GitHub Actions, copy the [manual workflow](skills/klv-regression/assets/check.yml) to .github/workflows/ and adjust its inputs. The action is pinned to the tested source revision and verifies the binary before running it. [View the integration tests](https://github.com/Mattbusel/misb/actions/workflows/test-agent-plugin.yml).
