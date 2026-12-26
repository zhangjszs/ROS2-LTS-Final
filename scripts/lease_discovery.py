"""Test-only Fast DDS graph discovery and arbiter writer attribution. No ROS imports."""
from pathlib import Path


def replacement_env(rmw, environ, cwd):
    """Use a child-local graph profile only for a stock, localhost Fast DDS run.

    A lost initial graph update can cost a full heartbeat. Allow retransmission
    within the original discovery window without changing any application QoS.
    None means Popen inherits all caller settings unchanged.
    """
    if rmw != "rmw_fastrtps_cpp" or environ.get("ROS_LOCALHOST_ONLY") != "1":
        return None
    if any(key in environ for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE",
                                     "FASTDDS_ENVIRONMENT_FILE", "RMW_FASTRTPS_USE_QOS_FROM_XML",
                                     "SKIP_DEFAULT_XML")):
        return None
    if any((cwd / name).exists() for name in ("DEFAULT_FASTRTPS_PROFILES.xml", "DEFAULT_FASTDDS_PROFILES.xml")):
        return None
    profile = Path(__file__).resolve().with_name("lease_graph_heartbeat.xml")
    return {**environ, "FASTRTPS_DEFAULT_PROFILES_FILE": str(profile.resolve(strict=True))}


def sink_counts(rows, spawned_ns):
    """Diagnostic only. A consumed frame is never evidence of the node name."""
    counts = {}
    for row in rows:
        if row["consumed_ns"] >= spawned_ns:
            by_gid = counts.setdefault(row["topic"], {})
            gid = row["writer_gid"]
            by_gid[gid] = by_gid.get(gid, 0) + 1
    return counts


def resolve_writers(graph, active_name, retired, pending_gids):
    """Require named publishers on both topics, preserving any pending GIDs across polls."""
    active, discovered_retired = {}, {}
    graph_ready = set(graph) == {"/vehicle_command", "/system/state"}
    for topic, endpoints in graph.items():
        candidates = set()
        pending = pending_gids.setdefault(topic, set())
        unresolved_now = False
        for endpoint in endpoints:
            name, gid = endpoint["name"], endpoint["gid"]
            assert gid and int(gid, 16) != 0, endpoint
            if (retired is not None and name == "_NODE_NAME_UNKNOWN_"
                    and endpoint["namespace"] == "_NODE_NAMESPACE_UNKNOWN_"
                    and gid != retired[topic]):
                # Fast DDS may advertise the new endpoint before its ROS
                # name metadata. It is not ready until this same GID is named.
                pending.add(gid)
                unresolved_now = True
                continue
            assert endpoint["namespace"] == "/", endpoint
            if retired is not None and gid == retired[topic]:
                assert name == "command_arbiter_node", endpoint
                discovered_retired[topic] = gid
            else:
                assert name == active_name, f"unexpected publisher on {topic}: {endpoint}"
                candidates.add(gid)
        if retired is not None:
            # A named writer seen before the other topic is ready also pins
            # its identity. Never switch GIDs between two partial snapshots.
            pending.update(candidates)
            assert len(pending) <= 1, f"unexpected replacement writer GID(s) on {topic}"
        if unresolved_now or len(candidates) != 1:
            graph_ready = False
        else:
            assert pending <= candidates, f"unresolved previous candidate on {topic}"
            active[topic] = next(iter(candidates))
    return (active, discovered_retired) if graph_ready else None
