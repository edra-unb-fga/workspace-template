# Bring a repair back

You found a bug in the platform while working in your workspace. Try the repair with your own workspace,
then open a pull request here. Do not edit `../platform`: an upgrade replaces it. A bug in a file that you
copied from the example is repaired in your copy, and in `example_workspace/` for everybody else.

## Try it with your workspace

Run `pad_demo down` in your workspace; the guide on [published images](published.md) defines that command.
Fork the repository on GitHub. Then, in the folder that holds your workspace, start from the version you
use, here v0.2.1:

```bash
git clone https://github.com/<you>/workspace-template.git platform-source
cd platform-source
git switch -c fix/<name> v0.2.1
```

Make the repair, with a test that fails without it. Still in `platform-source`, build the platform from
source, then use it in your workspace. The first build takes long and needs about 11 GB more disk.

```bash
tools/demo build && tools/demo dev-build --platform-dev
export PLATFORM="$PWD"
cd ../pad-workspace
source_demo() { EDRA_PROJECT_ROOT="$PWD" "$PLATFORM/tools/demo" "$@"; }
source_demo dev-build --clean
source_demo test
source_demo up pad_visit --software --shadows off
source_demo mission
source_demo down
```

A workspace that needs `deps` cannot be tried this way: the source images lack those packages.
To go back to the published platform, run `pad_demo dev-build --clean`.

## Open the pull request

From your workspace:

```bash
cd ../platform-source
tools/demo check
git add -A && git commit -m '<what is repaired>'
git remote add upstream https://github.com/edra-unb-fga/workspace-template.git
git fetch upstream && git rebase upstream/main
git push -u origin fix/<name>
```

Open the pull request against `main` and say what you saw in your workspace and what you flew.
[CONTRIBUTING](../CONTRIBUTING.md) says which tests and flights a change needs.
