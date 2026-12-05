# rclrs 0.8.0, patched for the rcl_action return codes Lyrical uses

This was the crates.io `rclrs` 0.8.0 package, byte for byte (`.cargo_vcs_info.json`: upstream commit
`c36e7a3040c3a2e299521591747b23b7e8b62a18`), and then **one file was changed: `src/error.rs`**.
`mio_gateway` uses it through `[patch.crates-io]` in its `Cargo.toml`. `mio_safety_supervisor` does
not: it has no action client or server, and the codes it can meet (401, 601, 801) were always right.

## What changed

`RclReturnCode`'s action variants are `ACTION_BASE + offset`, with `ACTION_BASE` 2000 on Humble and
Jazzy and 4000 on every later distro. The variant set is unchanged. This is upstream's own fix,
applied unchanged: **ros2-rust/ros2_rust#730** ("fix(error): use the 4XXX rcl_action return codes on
Kilted and later"), open and unreleased when this was vendored on 2026-12-05.

Check it: `diff -r ~/.cargo/registry/src/*/rclrs-0.8.0 third_party/rclrs-0.8.0-patched` shows
only `src/error.rs` (which carries a modification notice on its first line), this README and
`LICENSE`.

## Licence

rclrs is Apache-2.0. The crates.io package ships no licence file, so `LICENSE` is upstream's, from
ros2-rust/ros2_rust at the commit above. The change to `src/error.rs` is marked in that file, as
Apache-2.0 §4(b) asks.

CI does not compile this directory: the `gateway` job runs `cargo test` without the `ros` feature,
on an image with no ROS, and the `ros` build needs a sourced Lyrical. It is built locally by
`./build.sh --packages-select mio_gateway` and exercised by `foreign_goal_proof.sh`.

## Why

ros2/rcl#1191 moved the rcl_action codes from 2XXX to 4XXX starting with Kilted. In
`/opt/ros/lyrical/include/rcl/rcl/types.h`, `RCL_RET_ACTION_CLIENT_TAKE_FAILED` is **4103** and
`RCL_RET_ACTION_SERVER_TAKE_FAILED` is **4201**; rclrs 0.8.0 (`src/error.rs:324`, `:328`) still had
2103 and 2201. So 4103 came back as `UnknownRclError`, which `is_take_failed()` (`src/error.rs:99`)
does not match, so `take_failed_as_none()` (`src/error.rs:644`) returned it as an error, out of
`ActionClientExecutable::execute` (`src/action/action_client.rs:877`) and `WaitSet::wait`
(`src/wait_set.rs:148`), and the `WaitSetRunner` holding the action client ended for good
(`src/wait_set/wait_set_runner.rs:193`). Nothing logs it, and `spin()` does not return while any
other worker is still running.

What triggers it: a Nav2 goal sent by any other client (`ros2 action send_goal`, RViz, mio_power,
mio_patrol). On rmw_fastrtps the gateway's action client is then reported ready with nothing for it
to take: a temporary probe counted six `RCL_RET_ACTION_CLIENT_TAKE_FAILED`, all now harmless, in one
run of `src/mio_gateway/scripts/foreign_goal_proof.sh`. In the same script,
the unpatched gateway lived through its own goal and died on the foreign one.

## When to delete this

When an rclrs release carries #730: point `mio_gateway` back at crates.io, delete this directory,
and run `src/mio_gateway/scripts/foreign_goal_proof.sh`.
