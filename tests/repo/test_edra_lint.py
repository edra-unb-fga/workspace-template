"""Exercise checks on isolated sources without importing ROS or compiling trees."""

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest
from yaml.constructor import ConstructorError

import edra_pytest
import packages
import yamlio
from edra_lint import actionlint_all, blame_revs
from edra_lint.__main__ import main
from edra_lint.core import lint
from edra_lint.files import repository_files
from edra_lint.rules import REGISTRY
from edra_lint.rules.resources import VALID_SERVICES
from edra_lint.rules.topics import CAMERA, PX4

pytestmark = pytest.mark.repo
ROOT = edra_pytest.repo_root()
FIXTURES = ROOT / 'tests/repo/fixtures/edra_lint'


def write(root, name, body):
    path = root / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(body, encoding='utf-8')


@pytest.mark.parametrize(
    ('rule', 'name', 'count'),
    [
        ('EDRA000', 'src/demo.py', 4),
        ('EDRA001', 'tools/failsafe.py', 3),
        ('EDRA002', 'src/config/demo.yaml', 2),
        ('EDRA003', 'src/observer/node.py', 9),
        ('EDRA004', 'src/demo.py', 6),
        ('EDRA005', 'tools/consumer.py', 4),
        ('EDRA006', 'src/mission/trees/flight.xml', 3),
        ('EDRA007', 'settings.yml', 1),
        ('EDRA009', 'src/bringup/flight.launch.py', 3),
        ('EDRA012', 'src/example_pkg/package.xml', 3),
        ('EDRA014', 'README.md', 3),
        ('EDRA015', 'src/mission/src/nodes.cpp', 5),
    ],
)
def test_rule_fixtures(tmp_path, rule, name, count):
    enabled = {rule, 'EDRA002'} if rule == 'EDRA000' else {rule}
    if rule == 'EDRA014':
        write(tmp_path, 'docs/linting.md', ' '.join(REGISTRY))
    for variant, expected in [('bad', count), ('good', 0)]:
        fixture = next((FIXTURES / rule).glob(f'{variant}.*'))
        write(tmp_path, name, fixture.read_text())
        findings, used = lint(tmp_path, enabled)
        assert len(findings) == expected, findings
        assert all(f.rule == rule and f.path == name and f.line > 0 and f.col > 0 for f in findings)
        assert used == int(rule == 'EDRA000' and variant == 'good')


def test_generated_catalogue_and_clean_checkout(capsys):
    assert main(['--list-rules', '--format', 'md']) == 0
    catalogue = capsys.readouterr().out
    assert catalogue == (ROOT / 'docs/linting.md').read_text()
    assert set(REGISTRY) == {p.name for p in FIXTURES.iterdir() if p.is_dir()}
    assert all(f'### {key} — {rule.name}' in catalogue for key, rule in REGISTRY.items())
    assert lint(ROOT) == ([], 1)
    assert lint(ROOT, {'EDRA004'}) == ([], 1)


def test_only_real_language_comments_can_exempt_the_matching_line(tmp_path):
    write(tmp_path, 'README.md', '<!-- edra: allow EDRA999 -->')
    write(tmp_path, 'tools/example.sh', "cat <<'EOF'\n# edra: allow EDRA999\nEOF\n")
    write(tmp_path, 'src/CMakeLists.txt', 'message([=[\n# edra: allow EDRA999\n]=])')
    write(tmp_path, 'src/demo.yaml', 'a: "# edra: allow EDRA999"\nb: |\n  # edra: allow EDRA999\n')
    write(tmp_path, 'src/ignored.py', 's = "# edra: allow EDRA002 -- in a string literal"\nt = "/evaluation"')
    write(
        tmp_path,
        'src/task.cpp',
        """
const char *s = R"(// edra: allow EDRA999)";
/* // edra: allow EDRA999 */
std::this_thread::sleep_for(1ms); // edra: allow EDRA004 -- only in this test
std::this_thread::sleep_until(deadline);
""",
    )
    write(
        tmp_path,
        'src/mission/trees/task.xml',
        """
<root BTCPP_format="4">
  <!-- edra: allow EDRA006 - - intentional fixture -->
  <BehaviorTree/>
  <BehaviorTree/>
</root>
""",
    )
    findings, used = lint(tmp_path, {'EDRA000', 'EDRA002', 'EDRA004', 'EDRA006'})
    assert used == 2
    assert [(f.rule, f.line) for f in findings] == [('EDRA002', 2), ('EDRA004', 5), ('EDRA006', 5)]
    assert lint(tmp_path, {'EDRA000'}) == ([], 0)


@pytest.mark.parametrize(
    ('path', 'content'),
    [
        ('src/nav/controller.py', 'import px4_msgs.msg as messages'),
        ('tools/watch.py', 'from px4_msgs import msg'),
        ('tools/failsafe.py', 'from px4_msgs.msg import VehicleStatus'),
        ('tools/failsafe.py', 'node.create_publisher(Status, topic, 10)'),
        ('src/nav/package.xml', '<package><exec_depend>px4_msgs</exec_depend></package>'),
        ('src/nav/CMakeLists.txt', 'find_package(\n  px4_msgs REQUIRED)'),
        ('src/nav/flight.hpp', '#include <px4_msgs/msg/vehicle_command.hpp>'),
        ('src/nav/flight.cpp', 'auto topic = "/fmu/in/commands";'),
        ('tools/commands.py', 'topic = "/fmu/in/vehicle_command"'),
    ],
)
def test_px4_boundary(tmp_path, path, content):
    write(tmp_path, path, content)
    write(tmp_path, 'src/px4_flight_adapter/node.py', "import px4_msgs\ncmd = '/fmu/in/vehicle_command'")
    write(tmp_path, 'src/demo/CMakeLists.txt', '# find_package(px4_msgs)')
    findings, _ = lint(tmp_path, {'EDRA001'})
    assert [f.path for f in findings] == [path]


def test_the_failsafe_test_may_publish_its_sign_of_life_only(tmp_path):
    body = """
from flight_interfaces.msg import MissionProgress
from flight_interfaces.msg import VehicleState
life = node.create_publisher(MissionProgress, '/flight/mission_progress', 10)
life.publish(message)
other = node.create_publisher(VehicleState, '/flight/state', 10)
other.publish(message)
"""
    write(tmp_path, 'tools/failsafe.py', body)
    findings, _ = lint(tmp_path, {'EDRA001'})
    assert [(f.path, f.line) for f in findings] == [('tools/failsafe.py', 6), ('tools/failsafe.py', 7)]


def test_telemetry_exception_never_waives_topic_single_source(tmp_path):
    write(
        tmp_path,
        'tools/failsafe.py',
        """
from px4_msgs.msg import VehicleStatus
node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status', observe, qos)
other = '/fmu/in/vehicle_command'
""",
    )
    findings, _ = lint(tmp_path, {'EDRA001', 'EDRA005'})
    assert [(f.rule, f.line) for f in findings] == [('EDRA001', 4), ('EDRA005', 3), ('EDRA005', 4)]


def test_qos_assignment_alias_and_nested_callback_scope(tmp_path):
    body = (
        (FIXTURES / 'EDRA003/good.py')
        .read_text()
        .replace('class Observer', 'sensor_alias = sensor\nclass Observer')
        .replace('qos_profile=sensor', 'qos_profile=sensor_alias')
    )
    write(tmp_path, 'src/observer.py', body)
    write(
        tmp_path,
        'src/main.py',
        """
from time import sleep
def main():
    def callback():
        def deeper():
            sleep(1)
""",
    )
    findings, _ = lint(tmp_path, {'EDRA003', 'EDRA004'})
    assert [(f.rule, f.line) for f in findings] == [('EDRA004', 6)]


@pytest.mark.parametrize(
    ('ext', 'content'),
    [
        ('py', 'remappings = [("foo", "/evaluation/pose")]'),
        ('cpp', 'auto topic = "/evaluation";'),
        ('xml', '<remap from="topic" to="/evaluation/pose"/>'),
        ('rviz', 'Value: /evaluation/pose'),
        ('py', 'truth = Path("/run/reference/evaluation/arena.json")'),
        ('cpp', 'std::ifstream truth("/run/reference/evaluation/arena.json");'),
        ('py', 'truth = Path("/run/reference") / "evaluation/arena.json"'),
        ('yaml', 'arena: /opt/reference/scenarios/arenas/pads.yaml'),
    ],
)
def test_ground_truth_isolation(tmp_path, ext, content):
    write(tmp_path, f'src/pkg/node.{ext}', content)
    write(tmp_path, f'tools/probe.{ext}', content)
    assert len(lint(tmp_path, {'EDRA002'})[0]) == 1


def test_observer_keyword_qos_and_inline_callback(tmp_path):
    body = (FIXTURES / 'EDRA003/good.py').read_text().replace('qos_profile=sensor', 'qos_profile=10')
    body = body.replace('self.image, sensor', 'lambda img: cv2.resize(img), sensor')
    write(tmp_path, 'src/observer/node.py', body)
    write(tmp_path, 'src/camera_tools/node.py', body)
    findings, _ = lint(tmp_path, {'EDRA003'})
    assert len(findings) == 2
    assert any('qos_profile_sensor_data' in f.message for f in findings)
    assert any('OpenCV' in f.message for f in findings)


def test_xml_directives_do_not_hide_invalid_tree_syntax(tmp_path):
    write(
        tmp_path,
        'src/pkg/trees/tree.xml',
        """
<root BTCPP_format="4">
  <!-- edra: allow EDRA002 -- only in the fixture -->
  <Task topic="/evaluation"/>
</root>
""",
    )
    findings, used = lint(tmp_path, {'EDRA000', 'EDRA002', 'EDRA006'})
    assert used == 0
    assert [f.rule for f in findings] == ['EDRA000', 'EDRA002', 'EDRA006']
    assert '"--"' in findings[0].message
    assert 'Invalid tree XML' in findings[2].message


def test_xml_double_hyphen_rejected_in_non_tree_xml_and_valid_form_passes(tmp_path):
    write(
        tmp_path,
        'src/sim/bad.sdf',
        """
<sdf version="1.9">
  <!-- edra: allow EDRA002 -- invalid raw double hyphen -->
  <param name="topic">/evaluation/pose</param>
</sdf>
""",
    )
    write(
        tmp_path,
        'src/sim/good.sdf',
        """
<sdf version="1.9">
  <!-- edra: allow EDRA002 - - valid XML directive form -->
  <param name="topic">/evaluation/pose</param>
</sdf>
""",
    )
    findings, used = lint(tmp_path, {'EDRA000', 'EDRA002'})
    assert used == 1
    assert [(f.path, f.rule) for f in findings] == [
        ('src/sim/bad.sdf', 'EDRA000'),
        ('src/sim/bad.sdf', 'EDRA002'),
    ]


def test_xml_script_content_buffered_across_newlines_and_entities(tmp_path):
    write(
        tmp_path,
        'src/pkg/trees/multiline.xml',
        """
<root BTCPP_format="4">
  <BehaviorTree ID="Multiline">
    <Script>
      topic
      := &#x2f;evaluation/pose
    </Script>
  </BehaviorTree>
</root>
""",
    )
    write(
        tmp_path,
        'src/pkg/trees/entity.xml',
        """
<root BTCPP_format="4">
  <BehaviorTree ID="Entity">
    <Script>topic:=&#x2f;evaluation/pose</Script>
  </BehaviorTree>
</root>
""",
    )
    findings, _ = lint(tmp_path, {'EDRA002'})
    assert [(f.path, f.rule) for f in findings] == [
        ('src/pkg/trees/entity.xml', 'EDRA002'),
        ('src/pkg/trees/multiline.xml', 'EDRA002'),
    ]


def test_px4_boundary_catches_combined_remap_strings(tmp_path):
    write(tmp_path, 'src/nav/launch.yaml', 'remap: cmd:=/fmu/in/vehicle_command\n')
    findings, _ = lint(tmp_path, {'EDRA001'})
    assert [(f.path, f.rule) for f in findings] == [('src/nav/launch.yaml', 'EDRA001')]


def test_observer_accepts_referenced_module_import_and_rejects_unused_module_import(tmp_path):
    original = (FIXTURES / 'EDRA003/good.py').read_text()
    base = original.replace(
        'from camera_tools.perception import LatestSlot as Slot, evaluate_freshness as fresh',
        'import camera_tools.perception as perception',
    )
    assert base != original
    write(tmp_path, 'src/used/node.py', base + '\n_slot = perception.LatestSlot\n_fn = perception.evaluate_freshness\n')
    write(tmp_path, 'src/unused/node.py', base)
    findings, _ = lint(tmp_path, {'EDRA003'})
    assert [(f.path, f.rule) for f in findings] == [
        ('src/unused/node.py', 'EDRA003'),
        ('src/unused/node.py', 'EDRA003'),
    ]


def test_detector_built_on_the_shared_node_must_not_fly(tmp_path):
    base = 'from camera_tools.detector import DetectorNode\n'
    write(tmp_path, 'src/good/node.py', base)
    write(tmp_path, 'src/bad/node.py', base + 'from flight_interfaces.action import Land\n')
    write(tmp_path, 'src/worse/node.py', base + 'client = ActionClient(node, Land, topic)\n')
    write(tmp_path, 'src/own/node.py', base + 'class PadNode(DetectorNode):\n    pass\n')
    write(
        tmp_path,
        'src/heir/node.py',
        'from own.node import PadNode\nfrom flight_interfaces.srv import Hold\nclass BigPad(PadNode):\n    pass\n',
    )
    fly = 'from flight_interfaces.action import Land\n'
    module = 'import camera_tools.detector\nclass X(camera_tools.detector.DetectorNode):\n    pass\n'
    write(tmp_path, 'src/module/node.py', fly + module)
    write(tmp_path, 'src/heir2/node.py', fly + 'import own.node as own\nclass Y(own.PadNode):\n    pass\n')
    findings, _ = lint(tmp_path, {'EDRA003'})
    assert {(f.path, f.rule) for f in findings} == {
        ('src/module/node.py', 'EDRA003'),
        ('src/heir2/node.py', 'EDRA003'),
        ('src/bad/node.py', 'EDRA003'),
        ('src/worse/node.py', 'EDRA003'),
        ('src/heir/node.py', 'EDRA003'),
    }


def test_shared_detector_is_an_observer_itself(tmp_path):
    source = (ROOT / 'src/camera_tools/camera_tools/detector.py').read_text()
    path = 'src/camera_tools/camera_tools/detector.py'
    write(tmp_path, path, source)
    assert lint(tmp_path, {'EDRA003'})[0] == []
    write(tmp_path, path, source.replace('self.image, SENSOR', 'self.image, 10'))
    assert [(f.path, f.rule) for f in lint(tmp_path, {'EDRA003'})[0]] == [(path, 'EDRA003')]
    write(tmp_path, path, 'from flight_interfaces.action import Land\n' + source)
    assert [(f.path, f.rule) for f in lint(tmp_path, {'EDRA003'})[0]] == [(path, 'EDRA003')]


def test_cpp_callbacks_and_test_exclusions(tmp_path):
    body = """
// std::this_thread::sleep_for(5ms);
const auto example = "rclcpp::spin_until_future_complete()";
future.wait_for(1s);
condition.wait_for(lock, 5ms);
std::this_thread::sleep_for(1s);
std::this_thread::sleep_until(deadline);
rclcpp::spin_until_future_complete(node, future);
"""
    for folder in ('src/pkg/test', 'src/pkg/tests', 'src/pkg/include'):
        write(tmp_path, f'{folder}/task.hpp', body)
    findings, _ = lint(tmp_path, {'EDRA004'})
    assert [f.line for f in findings] == [6, 7, 8]


@pytest.mark.parametrize(
    ('path', 'old', 'new'),
    [
        (CAMERA, '/camera/image_raw', '/camera/camera_info'),
        ('tools/scenario.py', 'camera_optical_frame', 'wrong_frame'),
        ('tools/scenario.py', '/camera/image_raw', '/camera/camera_info'),
        ('tools/scenario.py', '/camera/depth/camera_info', '/camera/depth/image_raw'),
    ],
)
def test_exact_topic_mirrors_reject_swaps(tmp_path, path, old, new):
    for name in {path, CAMERA, 'tools/scenario.py'}:
        write(tmp_path, name, (ROOT / name).read_text())
    assert lint(tmp_path, {'EDRA005'}) == ([], 0)
    original = (tmp_path / path).read_text()
    write(tmp_path, path, original.replace(old, 'TEMP').replace(new, old).replace('TEMP', new))
    findings, _ = lint(tmp_path, {'EDRA005'})
    assert findings and all('must match' in f.message for f in findings)


def test_a_saved_view_of_a_team_may_name_any_camera_topic(tmp_path):
    view = 'Value: /camera/other\n'
    write(tmp_path, 'src/training/config/pads.rviz', view)
    write(tmp_path, CAMERA, (ROOT / CAMERA).read_text())
    assert lint(tmp_path, {'EDRA005'}) == ([], 0)
    write(tmp_path, 'src/training/config/pads.rviz', 'Value: /fmu/out/vehicle_status\n')
    write(tmp_path, 'src/reference_bringup/config/mission.rviz', view)
    findings = {f.path: f.message for f in lint(tmp_path, {'EDRA005'})[0]}
    assert 'Raw topic' in findings['src/training/config/pads.rviz']
    assert 'must match' in findings['src/reference_bringup/config/mission.rviz']


def test_only_versioned_px4_literals_are_allowed(tmp_path):
    write(
        tmp_path,
        PX4,
        """
TOPIC = versioned_px4_topic('/fmu/in/control', Control)
OTHER = '/fmu/out/status'
""",
    )
    assert [f.line for f in lint(tmp_path, {'EDRA005'})[0]] == [3]


def test_mission_ids_are_local_and_unique_across_files(tmp_path):
    tree = (FIXTURES / 'EDRA006/good.xml').read_text()
    write(tmp_path, 'src/one/trees/a.xml', tree)
    write(tmp_path, 'src/one/trees/b.xml', tree)
    write(tmp_path, 'src/two/trees/a.xml', tree)
    write(tmp_path, 'src/two/config/mission.yaml', 'tree: Fly')
    write(tmp_path, 'src/three/config/mission.yaml', 'tree: Fly')
    write(tmp_path, 'src/three/config/cameras.yaml', 'camera: optical')
    write(tmp_path, 'src/three/trees/broken.xml', '<root>')
    findings, _ = lint(tmp_path, {'EDRA006'})
    assert [f.path for f in findings] == [
        'src/one/trees/b.xml',
        'src/three/config/mission.yaml',
        'src/three/trees/broken.xml',
    ]


def test_repository_files_skips_edra_directory(tmp_path):
    write(tmp_path, '.edra/platform/tools/demo', '')
    write(tmp_path, '.edra/compose.yaml', '')
    write(tmp_path, 'compose.yaml', '')
    assert list(repository_files(tmp_path)) == [Path('compose.yaml')]


def test_duplicate_keys_and_excluded_trees(tmp_path):
    for folder in (
        'build-core',
        'install',
        'log-sim',
        '.runtime',
        'artifacts',
        'src/px4_msgs',
        'tests/fixtures',
        'tests/repo/fixtures',
        '.github',
    ):
        for ext in ('.yaml', '.yml', '.rviz'):
            write(tmp_path, f'{folder}/data{ext}', 'a: 1\na: 2')
    findings, _ = lint(tmp_path, {'EDRA007'})
    assert len(findings) == 3 and all(f.line == 2 and f.path.startswith('.github/') for f in findings)


def test_orientation_links_and_missing_catalogue_rule(tmp_path):
    write(tmp_path, 'docs/linting.md', ' '.join(set(REGISTRY) - {'EDRA004'}))
    write(tmp_path, 'docs/guide.md', '[Local](../AGENTS.md#title)\n[Broken](not-here.md)')
    write(tmp_path, 'AGENTS.md', 'Long line ' * 200 + '\n[Guide](docs/guide.md)')
    write(tmp_path, 'src/pkg/AGENTS.md', '[Missing](absent.md)')
    write(tmp_path, 'docs/area/deep/page.md', '[Up](../../guide.md)\n[Broken](gone.md)')
    write(
        tmp_path,
        'src/pkg/package.xml',
        '<package format="3"><name>alpha_pkg</name><export><edra_service>core</edra_service></export></package>',
    )
    write(
        tmp_path,
        'src/ignored/package.xml',
        '<package format="3"><name>ignored_pkg</name><export><edra_service>sim</edra_service></export></package>',
    )
    write(tmp_path, 'src/ignored/COLCON_IGNORE', '')
    findings, _ = lint(tmp_path, {'EDRA014'})
    assert [(f.path, 'Missing package' in f.message) for f in findings] == [
        ('docs/architecture.md', True),
        ('docs/area/deep/page.md', False),
        ('docs/guide.md', False),
        ('docs/linting.md', False),
        ('src/pkg/AGENTS.md', False),
    ]
    assert findings[1].message.endswith('gone.md')
    assert 'EDRA004' in findings[3].message
    write(tmp_path, 'docs/architecture.md', 'Prose mentions alpha_pkg without a table.\n')
    assert [f.path for f in lint(tmp_path, {'EDRA014'})[0] if 'Missing package' in f.message] == [
        'docs/architecture.md'
    ]
    write(
        tmp_path,
        'docs/architecture.md',
        '## Package & Service Module Map\n\n```markdown\n| Package | Service |\n| --- | --- |\n| alpha_pkg | core |\n```\n',
    )
    assert [f.path for f in lint(tmp_path, {'EDRA014'})[0] if 'Missing package' in f.message] == [
        'docs/architecture.md'
    ]
    write(tmp_path, 'docs/architecture.md', '## Package & Service Module Map\n\n| alpha_pkg | core |\n')
    assert [f.path for f in lint(tmp_path, {'EDRA014'})[0] if 'Missing package' in f.message] == [
        'docs/architecture.md'
    ]
    write(
        tmp_path,
        'docs/architecture.md',
        '## Package & Service Module Map\n\n| Package | Service |\n| --- | --- | --- |\n| alpha_pkg | core |\n',
    )
    assert [f.path for f in lint(tmp_path, {'EDRA014'})[0] if 'Missing package' in f.message] == [
        'docs/architecture.md'
    ]
    write(
        tmp_path,
        'docs/architecture.md',
        'Prose mentions alpha_pkg.\n\n## Package & Service Module Map\n\n| Package | Service |\n| --- | --- |\n| other_pkg | core |\n',
    )
    assert [f.path for f in lint(tmp_path, {'EDRA014'})[0] if 'Missing package' in f.message] == [
        'docs/architecture.md'
    ]
    write(
        tmp_path,
        'docs/architecture.md',
        '## Package & Service Module Map\n\n| Package | Service |\n| --- | --- |\n| `alpha_pkg` | `sim` |\n',
    )
    mismatch = [f.message for f in lint(tmp_path, {'EDRA014'})[0] if f.path == 'docs/architecture.md']
    assert len(mismatch) == 1 and 'service mismatch' in mismatch[0]
    write(
        tmp_path,
        'docs/architecture.md',
        '## Package & Service Module Map\n\n| Package | Service |\n| --- | --- |\n| `alpha_pkg` | `core` |\n',
    )
    assert [f for f in lint(tmp_path, {'EDRA014'})[0] if f.path == 'docs/architecture.md'] == []


def test_package_service_tag_matches_discovery_contract(tmp_path):
    assert set(VALID_SERVICES) == packages.ALLOWED_SERVICES
    for idx, service in enumerate(VALID_SERVICES):
        subdir = 'src/nested' if idx == 1 else 'src'
        write(
            tmp_path,
            f'{subdir}/pkg_{idx}/package.xml',
            f'<package format="3"><name>pkg_{idx}</name><export><edra_service>{service}</edra_service></export></package>',
        )
    # Ignored directory with missing tag and nested manifest inside an existing package are skipped.
    write(tmp_path, 'src/ignored/package.xml', '<package format="3"><name>ignored</name><export/></package>')
    write(tmp_path, 'src/ignored/COLCON_IGNORE', '')
    write(
        tmp_path, 'src/pkg_0/nested/package.xml', '<package format="3"><name>nested_ignored</name><export/></package>'
    )
    # Valid symlinked manifest is discovered and validated by both EDRA012 and packages.discover().
    target = tmp_path / 'external_package.xml'
    target.write_text(
        '<package format="3"><name>sym_pkg</name><export><edra_service>core</edra_service></export></package>',
        encoding='utf-8',
    )
    (tmp_path / 'src/sym_pkg').mkdir(parents=True)
    (tmp_path / 'src/sym_pkg/package.xml').symlink_to(target)
    assert lint(tmp_path, {'EDRA012'}) == ([], 0)
    assert {pkg.name for pkg in packages.discover(tmp_path)} == {'pkg_0', 'pkg_1', 'pkg_2', 'sym_pkg'}

    # Missing tag, duplicate package name, child element inside <name>, malformed XML, and dangling symlink fail both.
    write(tmp_path, 'src/missing/package.xml', '<package format="3"><name>missing_svc</name><export/></package>')
    write(
        tmp_path,
        'src/dup/package.xml',
        '<package format="3"><name>pkg_0</name><export><edra_service>core</edra_service></export></package>',
    )
    write(
        tmp_path,
        'src/bad_name/package.xml',
        '<package format="3"><name>valid<extra/></name><export><edra_service>core</edra_service></export></package>',
    )
    write(tmp_path, 'src/broken/package.xml', '<package><name>broken</name>')
    (tmp_path / 'src/dangling_link').symlink_to(tmp_path / 'does_not_exist')
    findings, _ = lint(tmp_path, {'EDRA012'})
    assert [(f.path, f.message.split(':')[0]) for f in findings] == [
        ('src/bad_name/package.xml', 'Expected exactly one plain valid identifier <name> element'),
        ('src/broken/package.xml', 'Invalid package manifest'),
        ('src/dangling_link', 'Dangling symlink under src/'),
        ('src/missing/package.xml', 'Missing <export><edra_service> tag'),
        ('src/pkg_0/package.xml', "Duplicate package name 'pkg_0' (also in src/dup/package.xml)"),
    ]
    with pytest.raises(ValueError, match='Dangling symlink'):
        packages.discover(tmp_path)
    (tmp_path / 'src/dangling_link').unlink()
    (tmp_path / 'src/broken/package.xml').unlink()
    (tmp_path / 'src/dup/package.xml').unlink()
    (tmp_path / 'src/missing/package.xml').unlink()
    with pytest.raises(ValueError, match='plain <name>'):
        packages.discover(tmp_path)


def test_cli_formats_and_selection(tmp_path, capsys):
    write(tmp_path, 'src/demo.py', 'topic = "/evaluation"')
    args = ['--root', str(tmp_path), '--rules', 'EDRA002,EDRA004']
    assert main([*args, '--format', 'json']) == 1
    first = capsys.readouterr().out
    assert main([*args, '--format', 'json']) == 1
    assert capsys.readouterr().out == first
    (finding,) = json.loads(first)
    assert set(finding) == {'rule', 'path', 'line', 'col', 'message', 'hint'}
    assert finding['line'] == 1 and finding['col'] == 9
    for mode, expected in [('text', 'src/demo.py:1:9'), ('github', '::error file=src/demo.py'), ('md', '**EDRA002**')]:
        assert main([*args, '--format', mode]) == 1
        assert expected in capsys.readouterr().out
    assert main(['--root', str(tmp_path), '--rules', 'EDRA004']) == 0
    for invalid in (['--rules', 'unknown'], ['--root', str(tmp_path / 'missing')], ['--format', 'unknown']):
        with pytest.raises(SystemExit) as error:
            main(invalid)
        assert error.value.code == 2


def test_camera_constants_import_without_ros():
    subprocess.run(
        [
            sys.executable,
            '-S',
            '-c',
            """
import sys
sys.path.insert(0, 'src/camera_tools')
import camera_tools.topics
assert 'rclpy' not in sys.modules
""",
        ],
        cwd=ROOT,
        check=True,
    )


def test_discover_cpp_and_shell_sources(tmp_path):
    for folder in (
        'build-core',
        'install',
        'log-sim',
        '.runtime',
        'artifacts',
        'src/px4_msgs',
        'tests/fixtures',
        'tests/group/fixtures',
    ):
        write(tmp_path, f'{folder}/x.cpp', '')
        write(tmp_path, f'{folder}/x.sh', '')
    write(tmp_path, 'include/a.hpp', '')
    write(tmp_path, 'main.cpp', '')
    write(tmp_path, 'tests/example with spaces.sh', '')
    write(tmp_path, 'tools/demo', '#!/usr/bin/env bash\n')
    write(tmp_path, 'tools/bin/gz', '#!/bin/bash -e\n')
    write(tmp_path, 'tools/bin/gz-env', '#!/usr/bin/env sh\n')
    write(tmp_path, 'docker/run', '#!/bin/sh\n')
    write(tmp_path, 'tools/helper', '#!/usr/bin/python3\n')
    write(tmp_path, 'outside', '#!/bin/sh\n')
    (tmp_path / 'symlink.sh').symlink_to('tools/demo')

    def discover(kind):
        return subprocess.check_output(
            [sys.executable, '-m', 'edra_lint.files', kind],
            cwd=tmp_path,
            env=os.environ | {'PYTHONPATH': str(ROOT / 'tools')},
            text=True,
        ).splitlines()

    assert discover('cpp') == ['include/a.hpp', 'main.cpp']
    assert discover('shell') == [
        'docker/run',
        'tests/example with spaces.sh',
        'tools/bin/gz',
        'tools/bin/gz-env',
        'tools/demo',
    ]


def test_actionlint_checks_workflows_and_unique_composite_steps(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    workflow = '.github/workflows/check.yaml'
    action = '.github/actions/example/action.yaml'
    write(tmp_path, workflow, 'name: check')
    write(tmp_path, action, 'runs:\n  steps:\n    - run: echo ok\n      shell: bash\n')
    example = 'example_workspace/.github/workflows/checks.yaml'
    write(tmp_path, example, 'name: checks')
    calls = []
    monkeypatch.setattr(subprocess, 'run', lambda args, **kwargs: calls.append((list(map(str, args)), kwargs)))
    actionlint_all.main()
    (workflows, options), (stdin, job) = calls
    assert workflows == ['actionlint', workflow, example] and options['check']
    assert stdin == ['actionlint', '-stdin-filename', action, '-'] and job['check']
    assert yamlio.load_unique(job['input'])['jobs']['composite'] == {
        'runs-on': 'ubuntu-24.04',
        'steps': [{'run': 'echo ok', 'shell': 'bash'}],
    }
    write(tmp_path, action, 'runs: {steps: [], steps: []}')
    with pytest.raises(ConstructorError, match='duplicate key'):
        actionlint_all.main()


def test_blame_revs_syntax_needs_no_git(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv('PATH', '')
    path = Path('.git-blame-ignore-revs')
    path.write_text('# format\n\n' + 'a' * 40 + '\n')
    blame_revs.main([str(path)])
    for invalid in ('HEAD', 'A' * 40, '0' * 39, 'f' * 41, ' ' + 'a' * 40, 'a' * 40 + ' # comment'):
        path.write_text(invalid)
        with pytest.raises(SystemExit):
            blame_revs.main([str(path)])


def test_blame_revs_checks_history_only_when_requested(git_repo):
    initial = git_repo('rev-parse', 'HEAD')
    git_repo('commit', '--allow-empty', '-qm', 'later')
    later = git_repo('rev-parse', 'HEAD')
    git_repo('checkout', '--detach', '-q', initial)
    path = Path('.git-blame-ignore-revs')
    path.write_text(initial)
    blame_revs.main(['--check-ancestry', str(path)])
    path.write_text(later)
    blame_revs.main([str(path)])
    with pytest.raises(SystemExit):
        blame_revs.main(['--check-ancestry', str(path)])


def test_blame_revs_refuses_a_shallow_clone(git_repo, tmp_path, monkeypatch, capsys):
    path = Path('.git-blame-ignore-revs')
    path.write_text('f' * 40 + '\n')
    git_repo('add', str(path))
    git_repo('commit', '-qm', 'wrong entry')
    git_repo('clone', '-q', '--depth=1', tmp_path.as_uri(), 'shallow')
    monkeypatch.chdir('shallow')
    blame_revs.main([str(path)])
    with pytest.raises(SystemExit):
        blame_revs.main(['--check-ancestry', str(path)])
    assert 'shallow clone' in capsys.readouterr().err


def test_template_accepts_inherited_ignore_file_but_rejects_new_unknown_revision(git_repo):
    path = Path('.git-blame-ignore-revs')
    path.write_text((ROOT / path).read_text())
    git_repo('add', str(path))
    git_repo('commit', '--amend', '-qm', 'create from template')
    blame_revs.main(['--check-ancestry', str(path)])
    git_repo('commit', '--allow-empty', '-qm', 'next')
    blame_revs.main(['--check-ancestry', str(path)])
    path.write_text(path.read_text() + 'f' * 40 + '\n')
    with pytest.raises(SystemExit):
        blame_revs.main(['--check-ancestry', str(path)])
