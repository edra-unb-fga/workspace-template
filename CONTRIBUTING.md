# Contributing

## Check a change

1. Run `tools/demo check` and `git diff --check`.
2. Run the tests your change touches with `tools/demo test`: [which tests there are](docs/verification.md).
3. For changes that run, fly them in the simulator. [AGENTS.md](AGENTS.md#definition-of-done) says which flights a change needs.

The [workflow](.github/WORKFLOW.md) has issues, branches and what CI runs. The pull request template asks what you checked and what you did not.

## See the documentation website

`tools/docs_site.py serve` builds and serves it on your computer (Python 3.12 with pip; the first run downloads the site tool). Start it again after editing a page.

## Who merges

A maintainer merges changes to flight code and makes releases.

## Monthly version updates

Dependabot opens up to two pull requests a month: one for the GitHub Actions, one for the Python tools. A maintainer looks at them like at any other change. A Python version is also written in other files, such as `docker/pins.json`, `docker/tools/Dockerfile` and [dependencies](docs/dependencies.md). The checks fail until they agree: change them in the same pull request. PX4, ROS 2, Gazebo and the base images are not included, because they change together.

## Three rules

- Before we build something ourselves, we look for the standard ROS 2, PX4 or Docker way, try it, and write the result down. A row in the [decision ledger](docs/decisions/README.md) is enough.
- A tool of our own above about 300 lines needs a maintainer's yes.
- Each release gets one short clean-up round. What is left becomes an issue, not a second round.
