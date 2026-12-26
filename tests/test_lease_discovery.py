"""No ROS required. Exercise the exact writer identity predicate used during restart."""
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from lease_discovery import replacement_env, resolve_writers, sink_counts


class DiscoveryTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.cwd = Path(tmp.name)
        self.env = {"ROS_LOCALHOST_ONLY": "1", "ROS_DOMAIN_ID": "152"}

    def test_profile_only_changes_graph_heartbeat_for_one_child(self):
        child = replacement_env("rmw_fastrtps_cpp", self.env, self.cwd)
        path = Path(child.pop("FASTRTPS_DEFAULT_PROFILES_FILE"))
        self.assertTrue(path.is_absolute())
        self.assertEqual(child, self.env)
        self.assertNotIn("FASTRTPS_DEFAULT_PROFILES_FILE", self.env)
        root = ET.parse(path).getroot()
        ns = "{http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles}"
        self.assertEqual([(e.tag, e.attrib, (e.text or "").strip()) for e in root.iter()], [
            (ns + "profiles", {}, ""),
            (ns + "publisher", {"profile_name": "ros_discovery_info", "is_default_profile": "false"}, ""),
            (ns + "times", {}, ""), (ns + "heartbeatPeriod", {}, ""),
            (ns + "sec", {}, "0"), (ns + "nanosec", {}, "250000000"),
        ])

    def test_external_settings_and_non_fastdds_are_inherited(self):
        self.assertIsNone(replacement_env("rmw_cyclonedds_cpp", self.env, self.cwd))
        self.assertIsNone(replacement_env("rmw_fastrtps_cpp", {}, self.cwd))
        for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE",
                    "FASTDDS_ENVIRONMENT_FILE", "RMW_FASTRTPS_USE_QOS_FROM_XML", "SKIP_DEFAULT_XML"):
            with self.subTest(key=key):
                self.assertIsNone(replacement_env("rmw_fastrtps_cpp", {**self.env, key: "1"}, self.cwd))
        for name in ("DEFAULT_FASTRTPS_PROFILES.xml", "DEFAULT_FASTDDS_PROFILES.xml"):
            path = self.cwd / name
            path.touch()
            self.assertIsNone(replacement_env("rmw_fastrtps_cpp", self.env, self.cwd))
            path.unlink()


class IdentityTests(unittest.TestCase):
    def setUp(self):
        self.old = {"/vehicle_command": "01", "/system/state": "02"}
        self.new = {"/vehicle_command": "03", "/system/state": "04"}
        self.pending = {}

    def graph(self, named=()):
        return {t: [dict(name="command_arbiter_node", namespace="/", gid=self.old[t]),
                    dict(name="replacement", namespace="/", gid=g) if t in named else
                    dict(name="_NODE_NAME_UNKNOWN_", namespace="_NODE_NAMESPACE_UNKNOWN_", gid=g)]
                for t, g in self.new.items()}

    def resolve(self, graph):
        return resolve_writers(graph, "replacement", self.old, self.pending)

    def test_receipt_is_not_identity_even_for_sustained_traffic(self):
        rows = [dict(topic=t, writer_gid=g, consumed_ns=i) for i in range(145) for t, g in self.new.items()]
        self.assertEqual(sink_counts(rows, 1), {t: {g: 144} for t, g in self.new.items()})
        for _ in range(300):
            self.assertIsNone(self.resolve(self.graph()))
        self.assertIsNone(self.resolve(self.graph(["/vehicle_command"])))
        self.assertEqual(self.resolve(self.graph(self.new)), (self.new, self.old))

    def test_wrong_identity_and_changed_pending_writer_are_rejected(self):
        self.assertIsNone(self.resolve(self.graph()))
        for update in ({"name": "other"}, {"namespace": "/other"}, {"gid": "ff"}, {"gid": "00"}):
            with self.subTest(update=update), self.assertRaises(AssertionError):
                graph = self.graph(self.new)
                graph["/system/state"][1].update(update)
                self.resolve(graph)

    def test_retired_only_and_silent_topic_are_not_ready(self):
        graph = self.graph(self.new)
        graph["/system/state"].pop()
        self.assertIsNone(self.resolve(graph))
        graph["/system/state"].clear()
        self.assertIsNone(self.resolve(graph))

    def test_partial_snapshot_cannot_prove_both_identities(self):
        graph = self.graph(self.new)
        del graph["/system/state"]
        self.assertIsNone(self.resolve(graph))

    def test_named_gid_cannot_change_while_other_topic_is_missing(self):
        graph = self.graph(self.new)
        graph["/system/state"].clear()
        self.assertIsNone(self.resolve(graph))
        updated = self.graph(self.new)
        updated["/vehicle_command"][1]["gid"] = "aa"
        with self.assertRaises(AssertionError):
            self.resolve(updated)

    def test_second_writer_is_rejected(self):
        graph = self.graph(self.new)
        graph["/vehicle_command"].append(dict(name="replacement", namespace="/", gid="ff"))
        with self.assertRaises(AssertionError):
            self.resolve(graph)
