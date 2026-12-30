"""Tests for scripts/nightly_ci_report.py (the Nightly workflow's issue reporter)."""

import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    "nightly_ci_report", ROOT / "scripts" / "nightly_ci_report.py"
)
report = importlib.util.module_from_spec(spec)
spec.loader.exec_module(report)


def job(name, conclusion):
    return {"id": hash(name), "name": name, "conclusion": conclusion}


def issue(number, group, branch="release-6.20"):
    return {"number": number, "body": f"{report.marker(branch, group)}\nbody"}


def test_plan_groups_jobs_by_nightly_caller():
    jobs = [
        job("linux / Release", "success"),
        job("linux / coverage", "failure"),
        job("macos / arm64-Release", "success"),
        job("freebsd / FreeBSD repro (VM)", "success"),
        job("toolchain / gcc (newest)", "skipped"),
        job("report", None),  # the running report job itself
    ]
    issues = [
        issue(7, "freebsd"),
        issue(8, "toolchain"),
        issue(9, "linux", "release-6.19"),
    ]
    actions = report.plan(jobs, issues, "release-6.20")
    assert [(a, g, n, [j["name"] for j in f]) for a, g, n, f in actions] == [
        ("create", "linux", None, ["linux / coverage"]),  # 6.19's issue doesn't count
        ("close", "freebsd", 7, []),
    ]  # a skipped group neither recovers nor fails


def test_plan_comments_on_an_open_issue_for_a_still_failing_group():
    actions = report.plan(
        [job("windows / windows-Release", "timed_out")],
        [issue(3, "windows")],
        "release-6.20",
    )
    assert [(a, n) for a, _, n, _ in actions] == [("comment", 3)]


def test_plan_keeps_a_group_failing_while_a_job_is_stale():
    jobs = [
        job("macos / arm64-Release", "success"),
        job("macos / arm64-Debug", "stale"),
    ]
    actions = report.plan(jobs, [issue(5, "macos")], "release-6.20")
    assert [(a, n) for a, _, n, _ in actions] == [("comment", 5)]


def test_job_log_retries_without_the_flag_older_gh_rejects(monkeypatch):
    def fake_gh(*args, stdin=None):
        if "--allow-escape-sequences" in args:
            raise report.subprocess.CalledProcessError(1, args)
        return "log text"

    monkeypatch.setattr(report, "gh", fake_gh)
    assert report.job_log("o/r", 1) == "log text"


def test_excerpt_keeps_the_lines_before_the_first_error():
    log = "\n".join(
        [f"2026-10-05T08:00:{i:02d}.0000000Z line {i}" for i in range(100)]
        + ["2026-10-05T08:01:40.0000000Z ##[error]Process completed with exit code 8."]
        + ["2026-10-05T08:01:41.0000000Z Post job cleanup."]
    )
    lines = report.excerpt(log).splitlines()
    assert lines[0] == "line 60" and lines[-1].startswith("##[error]")
    assert report.excerpt("2026-10-05T08:00:00.0Z only line") == "only line"
    assert report.excerpt("") == ""
    assert (
        report.excerpt("2026-10-05T08:00:00.0Z \x1b[36;1mcolored\x1b[0m") == "colored"
    )


def scheduled_run(**changes):
    return {
        "id": 42,
        "path": ".github/workflows/nightly.yml",
        "event": "schedule",
        "head_branch": "main",
        "head_sha": "abc",
        "head_repository": {"full_name": "o/r"},
        "status": "completed",
        "conclusion": "failure",
        "run_attempt": 1,
        **changes,
    }


def unassigned(name="macos / arm64-Release", **changes):
    return {
        "id": 101,
        "name": name,
        "status": "completed",
        "conclusion": "cancelled",
        "run_attempt": 1,
        "run_id": 42,
        "head_sha": "abc",
        "runner_id": 0,
        "runner_name": "",
        "steps": [],
        **changes,
    }


NO_RUNNER = {
    "annotation_level": "failure",
    "message": "The job was not acquired by Runner of type hosted even after multiple attempts",
}
CAPACITY = {
    "annotation_level": "notice",
    "message": "Due to capacity constraints, jobs targeting macOS arm64 runners may experience longer queue times.",
}


def test_retry_only_unassigned_macos_jobs_together(monkeypatch):
    calls = []

    def api(*args):
        calls.append(args)
        if args[-1].endswith("/annotations"):
            return json.dumps([NO_RUNNER, CAPACITY])
        if args[-1].endswith("/rerun-failed-jobs"):
            return ""
        return json.dumps(scheduled_run())

    monkeypatch.setattr(report, "gh", api)
    jobs = [
        unassigned(),
        unassigned("dartpy-wheels / macos-cp312-abi3-macosx_arm64", id=102),
        unassigned("filament / macos-15-Filament-functional", id=103),
        job("windows / Release", "success"),
        job("dartpy-wheels / publish", "skipped"),
    ]
    assert report.retry_capacity_failure("o/r", scheduled_run(), jobs)
    assert calls[-1] == (
        "api",
        "-X",
        "POST",
        "repos/o/r/actions/runs/42/rerun-failed-jobs",
    )
    assert sum("POST" in call for call in calls) == 1
    assert sum(call[-1].endswith("/annotations") for call in calls) == 3


def test_never_retry_mixed_or_executed_failures(monkeypatch):
    def no_write(*args):
        assert "POST" not in args
        return json.dumps([NO_RUNNER, CAPACITY])

    monkeypatch.setattr(report, "gh", no_write)
    for other in [
        job("linux / Release", "failure"),
        job("windows / Debug", "timed_out"),
        job("linux / Release", "stale"),
        job("linux / Release", None),
        unassigned("macos / unknown"),
        unassigned(runner_id=77),
        unassigned(runner_name="host"),
        unassigned(steps=[{"name": "Checkout"}]),
        unassigned(steps=None),
        unassigned(conclusion="failure"),
        unassigned(run_attempt=2),
        unassigned(head_sha="other"),
    ]:
        assert not report.retry_capacity_failure(
            "o/r", scheduled_run(), [unassigned(), other]
        )
    assert not report.retry_capacity_failure(
        "o/r", scheduled_run(), [job("macos / arm64-Release", "success")]
    )


def test_retry_requires_both_annotations_and_current_attempt(monkeypatch):
    def api(*args):
        assert "POST" not in args
        if args[-1].endswith("/annotations"):
            return json.dumps(notes)
        return json.dumps(latest)

    monkeypatch.setattr(report, "gh", api)
    latest = scheduled_run()
    for notes in [
        [],
        [CAPACITY],
        [NO_RUNNER],
        [dict(NO_RUNNER, annotation_level="notice"), CAPACITY],
    ]:
        assert not report.retry_capacity_failure("o/r", scheduled_run(), [unassigned()])
    notes = [NO_RUNNER, CAPACITY]
    latest = scheduled_run(run_attempt=2)
    # A concurrent manual rerun takes over reporting without another POST.
    assert report.retry_capacity_failure("o/r", scheduled_run(), [unassigned()])


def test_scheduled_reporting_and_retry_fallback(monkeypatch):
    writes = []
    run = scheduled_run()
    jobs = [unassigned(html_url="job")]
    failure = None

    def gh(*args, stdin=None):
        if args[0] == "api":
            path = args[-1]
            if path.endswith("/runs/42"):
                return json.dumps(run)
            if "--paginate" in args:
                return "\n".join(map(json.dumps, jobs))
            if path.endswith("/annotations"):
                if failure == "read":
                    raise subprocess.CalledProcessError(1, args)
                return json.dumps([NO_RUNNER, CAPACITY])
            if path.endswith("/rerun-failed-jobs"):
                writes.append("retry")
                if failure == "write":
                    raise subprocess.CalledProcessError(1, args)
                return ""
            assert path.endswith("/logs")
            return ""
        if args[:2] == ("issue", "list"):
            return json.dumps([issue(7, "macos", "main")])
        assert args[:3] == ("issue", "comment", "7")
        writes.append("report")
        return ""

    monkeypatch.setattr(report, "gh", gh)
    cli = ["report", "--repo", "o/r", "--run-id", "42", "--branch", "main"]
    first = cli + ["--first-scheduled-attempt"]
    run.update(html_url="run", run_started_at="2026-12-30")
    for failure, command, expected in [
        (None, first, ["retry"]),
        ("read", first, ["report"]),
        ("write", first, ["retry", "report"]),
        (None, first + ["--dry-run"], []),
        (None, cli, ["report"]),  # regular reporter never retries
    ]:
        writes.clear()
        monkeypatch.setattr(sys, "argv", command)
        report.main()
        assert writes == expected

    # A job hitting its time limit can mark the entire run cancelled even
    # though Nightly's !cancelled() reporter ran. Preserve that failure.
    run.update(conclusion="cancelled")
    jobs[:] = [unassigned(html_url="job", runner_id=7, runner_name="host")]
    for gate, expected in [("success", ["report"]), ("cancelled", []), ("skipped", [])]:
        jobs[1:] = [job("report", gate)]
        writes.clear()
        monkeypatch.setattr(sys, "argv", first)
        report.main()
        assert writes == expected

    for override in [
        {"event": "workflow_dispatch"},
        {"head_branch": "topic"},
        {"head_repository": {"full_name": "fork/r"}},
        {"path": ".github/workflows/other.yml"},
        {"status": "queued"},
        {"run_attempt": 2},
    ]:
        run = scheduled_run(**override)
        writes.clear()
        monkeypatch.setattr(sys, "argv", first)
        report.main()
        assert writes == []


def test_only_first_scheduled_attempt_can_request_a_retry():
    workflows = ROOT / ".github" / "workflows"
    nightly = yaml.load((workflows / "nightly.yml").read_text(), Loader=yaml.BaseLoader)
    followup = yaml.load(
        (workflows / "nightly_report.yml").read_text(), Loader=yaml.BaseLoader
    )
    assert followup["on"] == {
        "workflow_run": {
            "workflows": [nightly["name"]],
            "types": ["completed"],
            "branches": ["main"],
        }
    }
    reporter = followup["jobs"]["report"]
    assert "workflow_run.event == 'schedule'" in reporter["if"]
    assert "workflow_run.run_attempt == 1" in reporter["if"]
    assert reporter["permissions"]["actions"] == "write"
    assert "--first-scheduled-attempt" in reporter["steps"][-1]["run"]

    # Every eligible job must cause the dependent reporter to run on a retry.
    dependent = nightly["jobs"]["report"]
    assert {job.split(" / ")[0] for job in report.MACOS_JOBS} <= set(dependent["needs"])
    assert "!cancelled()" in dependent["if"]
    assert (
        "github.event_name == 'schedule' && github.run_attempt == 1"
        in dependent["env"]["DEFER_REPORT"]
    )
    assert dependent["steps"][-1]["if"] == "env.DEFER_REPORT == 'false'"
    assert dependent["permissions"]["actions"] == "read"
    assert "--first-scheduled-attempt" not in dependent["steps"][-1]["run"]
