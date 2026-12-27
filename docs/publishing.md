# Publishing the four platform images

A version tag must point to a commit reachable from `main`. Wait for a successful
[release workflow](../.github/workflows/release.yaml) before advertising that version.

The native jobs test each architecture. The `publish` job uses temporary
`staging-<run>-<attempt>` tags to assemble the indexes, build the platform bundle
and verify all four images. It records the exact references in the run's
`image-digests-<attempt>` artifact alongside `platform.json`.

The `promote` job pulls all four by digest with an empty Docker configuration.
If a new package is private, a package administrator must open the GitHub
organization's **Packages**, select that package, open **Package settings**,
then **Danger Zone → Change visibility → Public** and confirm. Check each of
`core`, `sim`, `tools` and `platform` separately. Public images can be downloaded
by anyone. The workflow never changes visibility.

After resolving a failure, open **Actions → the original run → Re-run failed jobs**.
If the run was cancelled, use **Re-run jobs** on the failed or cancelled job.
For a stopped promotion, rerun only `promote` while the artifact is available.
A full rebuild can produce different binaries even for the same commit.

The registry updates one tag at a time. Promotion checks all four destinations
before writing, skips matching tags and publishes the platform last. A conflict
stops the run. Keep the original tags and use a new version if the tested digests
are lost or different. The `platform_ref` line in the artifact identifies the
exact bundle users can extract.
