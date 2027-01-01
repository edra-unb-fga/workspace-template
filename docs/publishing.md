# Publishing the four platform images

A version tag must point to a commit reachable from `main`, with a successful full CI run,
whose [published guide](published.md) and [repair guide](repairs.md) name that version
(`v1.2.3-rc1` counts as `v1.2.3`). Wait for a successful
[release workflow](../.github/workflows/release.yaml) before advertising that version.

The native jobs test each architecture. The `publish` job uses temporary
`staging-<run>-<attempt>` tags to assemble the indexes, build the platform bundle
and verify all four images. It hands the four exact references to `promote` as
job outputs. It also records them in the run's `image-digests-<attempt>`
artifact alongside `platform.json`, for people to read.

The `promote` job pulls all four by digest with an empty Docker configuration.
If a new package is private, a package administrator must open the GitHub
organization's **Packages**, select that package, open **Package settings**,
then **Danger Zone → Change visibility → Public** and confirm. Check each of
`core`, `sim`, `tools` and `platform` separately. Public images can be downloaded
by anyone. The workflow never changes visibility.

After resolving a failure, open **Actions → the original run → Re-run failed jobs**.
If the run was cancelled, use **Re-run jobs** on the failed or cancelled job.
For a stopped promotion, rerun only `promote`: it gets the same references from
the earlier `publish` job, even if the artifact has expired. This works while
GitHub still allows a re-run of that run.
A full rebuild can produce different binaries even for the same commit.

If `publish` stops with `core ABI package mismatch`, one architecture was built from an older cache: run `gh cache delete --all`, then **Re-run all jobs**.

The registry updates one tag at a time. Promotion checks all four destinations
before writing, skips matching tags and publishes the platform last. A conflict
stops the run. Keep the original tags and use a new version if the tested digests
are lost or different. The `platform_ref` line in the artifact identifies the
exact bundle users can extract.
