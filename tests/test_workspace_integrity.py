import ast
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
EXPECTED_PACKAGES = [
    "rm_msgs",
    "rm_common",
    "rm_dbus",
    "rm_hw",
    "rm_hardware_interface",
]


def test_hygiene_and_licenses():
    assert not (REPO_ROOT / "src" / "ros2_control").exists()
    assert not (REPO_ROOT / "src" / "rm_common" / "cmake_commands.bat").exists()
    assert not list((REPO_ROOT / "src" / "rm_common" / "include" / "rm_common" / "decision").glob("*"))
    assert not (REPO_ROOT / "src" / "rm_hw" / "src" / "hardware_interface" / "hardware_interface.cpp").exists()
    assert (REPO_ROOT / "LICENSE").is_file()
    assert (REPO_ROOT / "THIRD_PARTY_NOTICES.md").is_file()


def test_no_ros1_leftovers_or_personal_paths():
    forbidden = [
        "xmlrpcpp",
        "xmlrpc-c",
        "XmlRpc",
        "ROS_ASSERT",
        "ros/ros.h",
        ".toSec()",
        "/home/stardust",
        "2409602366@qq.com",
    ]
    for path in (REPO_ROOT / "src").rglob("*"):
        if not path.is_file() or path.suffix not in {".hpp", ".h", ".cpp", ".txt", ".xml", ".yaml", ".py"}:
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        for needle in forbidden:
            assert needle not in text, f"Found forbidden token '{needle}' in {path.relative_to(REPO_ROOT)}"


def test_package_xml_and_metadata():
    for pkg in EXPECTED_PACKAGES:
        pkg_xml = REPO_ROOT / "src" / pkg / "package.xml"
        assert pkg_xml.is_file(), f"Missing {pkg_xml}"
        root = ET.parse(pkg_xml).getroot()
        assert root.findtext("name") == pkg
        desc = (root.findtext("description") or "").strip()
        assert desc and "TODO" not in desc, f"Placeholder description in {pkg}"
        licenses = [el.text.strip() for el in root.findall("license") if el.text]
        assert licenses and all("TODO" not in lic for lic in licenses), f"Bad license in {pkg}"
        maintainer = root.find("maintainer")
        assert maintainer is not None and maintainer.attrib.get("email") == "jinfeng.wang25@gmail.com"


def test_msgs_srvs_yaml_xml_and_python_parse():
    for rel in [
        "src/rm_msgs/msg/ActuatorState.msg",
        "src/rm_msgs/msg/DbusData.msg",
        "src/rm_msgs/msg/LowpassData.msg",
        "src/rm_msgs/srv/EnableImuTrigger.srv",
    ]:
        content = (REPO_ROOT / rel).read_text(encoding="utf-8").strip()
        assert content, f"Empty interface file: {rel}"

    assert "builtin_interfaces/Time[]" in (REPO_ROOT / "src/rm_msgs/msg/ActuatorState.msg").read_text()
    assert "---" in (REPO_ROOT / "src/rm_msgs/srv/EnableImuTrigger.srv").read_text()

    for path in (REPO_ROOT / "src").rglob("*.yaml"):
        yaml.safe_load(path.read_text(encoding="utf-8"))

    for path in (REPO_ROOT / "src").rglob("*.xml"):
        ET.parse(path)

    for path in (REPO_ROOT / "src").rglob("*.xacro"):
        ET.parse(path)

    for path in (REPO_ROOT / "src").rglob("*.py"):
        ast.parse(path.read_text(encoding="utf-8"), filename=str(path))


def test_markdown_relative_links_exist():
    link_re = re.compile(r"\[[^\]]+\]\(([^)]+)\)")
    for md_path in [REPO_ROOT / "README.md", REPO_ROOT / "THIRD_PARTY_NOTICES.md"]:
        text = md_path.read_text(encoding="utf-8")
        for match in link_re.finditer(text):
            target = match.group(1).strip()
            if target.startswith(("http://", "https://", "mailto:", "#")):
                continue
            target_path = (md_path.parent / target.split("#", 1)[0]).resolve()
            assert target_path.exists(), f"Broken link '{target}' in {md_path.name}"
