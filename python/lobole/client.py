#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Remote-control client for Loböle (start the app with --remote <port>).

Library:
    from lobole.client import Client
    d = Client(8437)
    d.call("add_feature", feature={"type": "Box", "name": "Box 1",
                                   "on": "Top",
                                   "width": 2, "depth": 2, "height": 2})
    print(d.call("get_state"))

CLI:
    python3 -m lobole.client <port> <method> ['<params-json>']
    python3 -m lobole.client 8437 get_state
    python3 -m lobole.client 8437 menu_click '{"path": "File/New"}'
    python3 -m lobole.client 8437 screenshot '{"path": "/tmp/shot.png"}'
"""
import json
import os
import socket
import sys
import time

from typing import Any, Callable

from lobole.errors import (CallTimedOut, ConnectionLost, ExpectationFailed,
                           ForeignInstance, LoboleError, NonFiniteError,
                           Refused, UnknownArgument, refusal)


ResponseObserver = Callable[[str, Any, BaseException | None], None]
_ACTIVE_OBSERVERS: list[ResponseObserver] = []


def active_observer() -> ResponseObserver | None:
    return _ACTIVE_OBSERVERS[-1] if _ACTIVE_OBSERVERS else None


def push_observer(observer: ResponseObserver) -> None:
    _ACTIVE_OBSERVERS.append(observer)


def pop_observer(observer: ResponseObserver | None = None) -> None:
    if not _ACTIVE_OBSERVERS:
        return
    if observer is None or _ACTIVE_OBSERVERS[-1] is observer:
        _ACTIVE_OBSERVERS.pop()
    elif observer in _ACTIVE_OBSERVERS:
        _ACTIVE_OBSERVERS.remove(observer)


RequestHook = Callable[[str, Any], None]
_REQUEST_HOOKS: list[RequestHook] = []


def push_request_hook(hook: RequestHook) -> None:
    """`hook(method, params)` sees every request any Client sends, before
    it is sent (lobole.stages records the paths a stage hands the app)."""
    _REQUEST_HOOKS.append(hook)


def pop_request_hook(hook: RequestHook) -> None:
    if hook in _REQUEST_HOOKS:
        _REQUEST_HOOKS.remove(hook)


def _check_result(method, result):
    """A strict client holds an answer to its row's typed `returns` column
    (docs/scripting/rpc.md#typed-results): every smoke runs strict, so a
    key the handler adds, drops or retypes without its row fails the test
    that saw it, instead of reaching a caller as a KeyError."""
    from lobole.rpc import RESULT_SCHEMAS
    schema = RESULT_SCHEMAS.get(method)
    if schema is None:
        return
    from lobole.contracts import validate
    try:
        validate(schema, result, method, "/result")
    except Refused as e:
        raise LoboleError(f"{method}: the answer breaks its returns "
                          f"contract — {e}") from None



def expectation_failed(method, misses, result):
    """ExpectationFailed for an answer whose `expect` missed: the sentences,
    and the checks from the result (a batch's under `expect`)."""
    checks = []
    if isinstance(result, dict):
        judged = result.get("expect", result)
        if isinstance(judged, dict):
            checks = judged.get("checks", [])
    applied = (" The batch was applied; undo takes it back."
               if method == "batch" else "")
    return ExpectationFailed(
        f"{method}: the expectation missed: " + "; ".join(misses) + "."
        + applied, misses, result, checks)


_UNKNOWN_IF_APPLIED = (
    "Whether the call was applied is not known: compare get_state's "
    "revision with the one before it, and send it again only if it has not "
    "moved.")


def plain_params(value):
    """`value` with every os.PathLike in it (a `pathlib.Path` given as a path
    parameter) replaced by the string it names, at any depth, so a typed
    contract sees the string it asks for."""
    if isinstance(value, os.PathLike):
        return os.fspath(value)
    if isinstance(value, dict):
        return {k: plain_params(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return type(value)(plain_params(v) for v in value)
    return value


def _jsonable(value):
    """A path parameter may be a `pathlib.Path` (or any os.PathLike): it goes
    over the wire as the string it names. Anything else JSON cannot hold is
    still an error."""
    if isinstance(value, os.PathLike):
        return os.fspath(value)
    raise TypeError(f"Object of type {type(value).__name__} is not JSON "
                    "serializable")


# --- Whose instance is it (docs/scripting/README.md#the-instance-registry) --
#
# An instance belongs to the tree that started it: tools/headless-preview.sh,
# tests/smoke_app.py and the MCP server's autostart put the starter's tree in
# its environment as LOBOLE_INSTANCE_OWNER, which `ping` answers as `owner`
# (and its registry entry records). One with none was launched by a human.
# A client sends a call that changes anything only to an instance of its own
# tree, so a session in one checkout cannot open its project in another's
# instance, or edit what a human has open; a read goes anywhere.
#
# That a human's instance is read-only holds for a client run from a source
# checkout, where agents work beside a human's window. An installed package
# has no checkout around it: scripting the app its user opened is what it is
# for, so it drives an instance nobody's tree owns, and still not another
# tree's.

DRIVE_ANY_ENV = "LOBOLE_DRIVE_ANY_INSTANCE"


def _tree_of(path):
    """The git top level holding `path`, else `path` itself, resolved -- the
    rule headless-preview.sh applies to its caller's directory."""
    import pathlib
    p = pathlib.Path(path).resolve()
    for d in (p, *p.parents):
        if (d / ".git").exists():
            return str(d)
    return str(p)


def package_checkout():
    """The source checkout this lobole package was imported from, or None
    for an installed one."""
    import pathlib
    here = pathlib.Path(__file__).resolve()
    if len(here.parents) > 2 and (here.parents[2] / ".git").exists():
        return str(here.parents[2])
    return None


def caller_trees():
    """The trees this process speaks for: the checkout whose lobole package
    it imported (the one a script in a worktree runs, wherever it was
    started), the tree of its working directory, and LOBOLE_INSTANCE_OWNER
    when it was itself started on a tree's behalf."""
    trees = set()
    checkout = package_checkout()
    if checkout:
        trees.add(checkout)
    try:
        trees.add(_tree_of(os.getcwd()))
    except OSError:
        pass
    if os.environ.get("LOBOLE_INSTANCE_OWNER"):
        trees.add(_tree_of(os.environ["LOBOLE_INSTANCE_OWNER"]))
    return trees


def _parent_of(pid):
    """`pid`'s parent: /proc where there is one, else `ps`; None unknown."""
    try:
        with open(f"/proc/{pid}/stat") as f:
            # The ppid is the second field after the parenthesised name.
            return int(f.read().rpartition(")")[2].split()[1])
    except OSError:
        pass
    if os.path.isdir("/proc/self"):
        return None  # a /proc that lacks it: the process is gone
    import subprocess
    try:
        out = subprocess.run(["ps", "-o", "ppid=", "-p", str(pid)],
                             capture_output=True, text=True, timeout=5)
        return int(out.stdout.strip())
    except (OSError, ValueError, subprocess.SubprocessError):
        return None


def _descends_from(pid, ancestor):
    """Whether process `pid` is `ancestor` or a child of it at any depth: an
    instance this process launched -- a test's, the MCP server's autostart
    -- is its own whatever its environment says."""
    seen = 0
    while isinstance(pid, int) and pid > 1 and seen < 64:
        if pid == ancestor:
            return True
        pid = _parent_of(pid)
        seen += 1
    return False


def mark_owned(env=None):
    """`env` (a copy of os.environ when None) with LOBOLE_INSTANCE_OWNER
    naming this process's tree, for a launcher to start an instance with:
    its calls then reach it from this tree."""
    env = dict(os.environ if env is None else env)
    if not env.get("LOBOLE_INSTANCE_OWNER"):
        env["LOBOLE_INSTANCE_OWNER"] = _tree_of(os.getcwd())
    return env


# A read that keeps something when given this parameter: check_model `run`
# stores the results of the studies it runs.
_WRITES_WITH = {"check_model": "run"}


def _reads_only(method, params=None):
    """Whether the call changes nothing an instance holds (MethodFlag
    ReadOnly, generated into lobole.rpc.READ_ONLY). A method this tree's
    table does not know counts as one that changes something."""
    from lobole.rpc import READ_ONLY
    if isinstance(params, dict) and params.get(_WRITES_WITH.get(method)):
        return False
    return method in READ_ONLY


class Client:
    """`strict`: an answer holding a non-finite number raises NonFiniteError
    instead of warning. Unset, it follows LOBOLE_REMOTE_STRICT=1, which
    tests/smoke_app.py sets, so every smoke runs strict."""

    def __init__(self, port, host="127.0.0.1", timeout=60.0, strict=None,
                 observer: ResponseObserver | None = None,
                 drive_any_instance: bool | None = None):
        """`drive_any_instance`: send calls that change something to an
        instance another tree started, or (from a source checkout) a human,
        which is refused (ForeignInstance) otherwise. Unset, it follows
        LOBOLE_DRIVE_ANY_INSTANCE=1."""
        self._address = (host, port)
        if drive_any_instance is None:
            drive_any_instance = os.environ.get(DRIVE_ANY_ENV) == "1"
        self.drive_any_instance = drive_any_instance
        # Whose instance answers this connection: checked once, before its
        # first call that changes something, and again after a reconnect.
        self._mine = None
        # Set while the client asks that itself: no hook or observer sees
        # its own `ping`.
        self._quiet = False
        self._timeout = timeout
        self.sock = socket.create_connection((host, port), timeout=timeout)
        # Read through our own buffer, not makefile(): a socket file that
        # has timed out refuses every later read, and a call that timed out
        # must leave the connection usable (closing it would cancel what the
        # app is still running for it: docs/scripting/sdk.md#errors).
        self._buffer = b""
        self._id = 0
        if strict is None:
            strict = os.environ.get("LOBOLE_REMOTE_STRICT") == "1"
        self.strict = strict
        self.observer = observer

    def _notify(self, method: str, result: Any,
                error: BaseException | None) -> None:
        if self._quiet:
            return
        obs = self.observer if self.observer is not None else active_observer()
        if obs is not None:
            obs(method, result, error)

    # `method` is POSITIONAL-ONLY, so an RPC with a parameter of that name —
    # `describe {method}` — is reachable as call("describe", method="x"). It
    # used to be an ordinary argument, the keyword collided with it, and the
    # workaround was to know to use request() instead.
    def call(self, method, /, **params):
        return self.request(method, params)

    def help(self, method=""):
        """What `method` does and takes — `method_help` below, the same
        answer the MCP server's help() gives for a method. With no method,
        the index. The documents and the worked examples the MCP server's
        help() also serves are lobole.mcp's (document_section, EXAMPLES).
        `call("help", method=...)` and `request("help", ...)` reach it too:
        the MCP instructions tell an agent to ask help(), and over this
        client that used to be "unknown method"."""
        return method_help(self.call, method)

    # Params as a DICT rather than keywords.
    def request(self, method, params=None, timeout=None):
        """`timeout` (seconds) overrides the connection default for THIS
        call. A modal solve on a fine mesh outlived the 60 s default, the
        client died mid-call, and the server finished anyway — which reads
        as a hang followed by a mystery. mesh_study/run_study want a long
        one (or run_study {async: true} + study_status polling)."""
        # `help` is answered here, from `describe`, rather than being a
        # second copy of the method table in the app (method_help).
        if method == "help":
            extra = sorted(set(params or {}) - {"method"})
            if extra:
                err = UnknownArgument(
                    f"unknown parameter(s) {extra} for 'help'. Accepted: "
                    "method",
                    {"operation": "help", "code": "unknown_argument",
                     "path": f"/params/{extra[0]}", "param": extra[0],
                     "expected": ["method"],
                     "observed": (params or {})[extra[0]],
                     "accepted": ["method"]})
                self._notify(method, None, err)
                raise err
            return self.help((params or {}).get("method", ""))
        self._ensure_connected(method)
        if not self.drive_any_instance and not _reads_only(method, params):
            self._check_owner(method)
        if not self._quiet:
            for hook in list(_REQUEST_HOOKS):
                hook(method, params)
        self._id += 1
        request = {"id": self._id, "method": method, "params": {} if params is None else params}
        line = json.dumps(request, allow_nan=False, default=_jsonable) + "\n"
        self._ensure_connected(method)
        previous = self.sock.gettimeout()
        if timeout is not None:
            self.sock.settimeout(timeout)
        try:
            # What failed before the request was written did not reach the
            # app: a stale socket (the app restarted, or closed an idle
            # connection) is found here, and the call is safe to send again.
            if self._peer_closed():
                self._drop()
                raise ConnectionLost(
                    f"{method}: the connection was closed before the call "
                    "was sent; nothing was sent", sent=False)
            try:
                self.sock.sendall(line.encode("utf-8"))
            except OSError as e:
                self._drop()
                raise ConnectionLost(
                    f"{method}: the connection failed while sending ({e}); "
                    "the call was not sent", sent=False) from e
            try:
                return self._answer(method)
            except TimeoutError:
                waited = timeout if timeout is not None else previous
                # The connection stays: closing it would cancel a call the
                # app runs for as long as its client is there, and the late
                # answer is skipped by the next call (its id is not that
                # call's).
                raise CallTimedOut(
                    f"{method}: no answer in {waited:g} s. The app is still "
                    f"running {method}; do not send it again. "
                    "`background_jobs` shows what is running; raise "
                    "`timeout`, or use `async` where the method takes it.",
                    method, waited) from None
            except ConnectionLost:
                self._drop()
                raise
            except OSError as e:
                self._drop()
                raise ConnectionLost(
                    f"{method}: the connection failed while the app had the "
                    f"call ({e}). {_UNKNOWN_IF_APPLIED}") from e
        finally:
            if timeout is not None and self.sock is not None:
                self.sock.settimeout(previous)

    def _check_owner(self, method):
        """Refuse `method`, before it is sent, when the instance on this
        connection is not this tree's (ForeignInstance). An installed
        package may also drive one that no tree owns: its user's."""
        if self._mine is True:
            return
        self._quiet = True
        try:
            info = self.request("ping")
        finally:
            self._quiet = False
        owner = info.get("owner") if isinstance(info, dict) else None
        pid = info.get("pid") if isinstance(info, dict) else None
        if isinstance(info, dict) and "owner" not in info:
            # An older build's ping: its registry entry says the same.
            for entry in Client.instances():
                if entry.get("port") == self._address[1] and \
                        entry.get("pid") == pid:
                    owner = entry.get("owner")
        trees = caller_trees()
        if (owner and _tree_of(owner) in trees) or \
                (isinstance(info, dict) and not owner and
                 not package_checkout()) or \
                _descends_from(pid, os.getpid()):
            self._mine = True
            return
        whose = (f"the instance on port {self._address[1]} was started from "
                 f"{owner}" if owner else
                 f"the instance on port {self._address[1]} was started by a "
                 "human (no tree owns it)")
        err = ForeignInstance(
            f"{method}: not sent: {whose}, not from this tree "
            f"({', '.join(sorted(trees))}), and {method} would change it. "
            "Reads still go through. Start an instance of your own "
            "(tools/headless-preview.sh --start <port>), or pass "
            f"drive_any_instance=True / {DRIVE_ANY_ENV}=1 to drive this one "
            "anyway.",
            {"operation": method, "code": ForeignInstance.CODE,
             "owner": owner or None, "caller": sorted(trees),
             "port": self._address[1], "pid": pid})
        self._notify(method, None, err)
        raise err

    def _readline(self):
        """One line from the app, or "" at the end of the stream. A timeout
        leaves what was read in the buffer, for the next call to finish."""
        while b"\n" not in self._buffer:
            chunk = self.sock.recv(1 << 16)
            if not chunk:
                return ""
            self._buffer += chunk
        line, _, self._buffer = self._buffer.partition(b"\n")
        return line.decode("utf-8")

    def _answer(self, method):
        """Read lines until this call's answer."""
        while True:
            line = self._readline()
            if not line:
                raise ConnectionLost(f"{method}: the app disconnected "
                                     "before answering. "
                                     + _UNKNOWN_IF_APPLIED)
            msg = json.loads(line)
            # A line the server could not parse is answered with a null id
            # (it cannot know ours); with one request in flight it is this
            # one's, and waiting for our id would wait forever.
            if msg.get("id") is None and str(
                    msg.get("error", "")).startswith("parse:"):
                err = refusal(msg["error"], msg.get("diagnostic"))
                self._notify(method, None, err)
                raise err
            # Anything else not ours is a late answer to a call that timed
            # out: skipped.
            if msg.get("id") == self._id:
                if "nonfinite" in msg:
                    said = (f"{method}: the answer held non-finite "
                            f"numbers, sent as null, at "
                            f"{', '.join(msg['nonfinite'][:5])}")
                    if self.strict:
                        nf_err = NonFiniteError(said, msg["nonfinite"],
                                                msg.get("result"))
                        self._notify(method, msg.get("result"), nf_err)
                        raise nf_err
                    import warnings
                    warnings.warn(said, RuntimeWarning, stacklevel=4)
                if "error" in msg:
                    err = refusal(msg["error"], msg.get("diagnostic"))
                    self._notify(method, None, err)
                    raise err
                if self.strict:
                    try:
                        _check_result(method, msg.get("result"))
                    except LoboleError as err:
                        self._notify(method, msg.get("result"), err)
                        raise
                if "expect_failed" in msg:
                    exp_err = expectation_failed(method, msg["expect_failed"],
                                                 msg.get("result"))
                    self._notify(method, msg.get("result"), exp_err)
                    raise exp_err
                res = msg.get("result")
                self._notify(method, res, None)
                return res

    def _ensure_connected(self, method):
        """A connection found closed is opened again, once, for the next
        call."""
        if self.sock is not None:
            return
        # Another instance may answer the port now.
        self._mine = None
        try:
            self.sock = socket.create_connection(self._address,
                                                 timeout=self._timeout)
        except OSError as e:
            raise ConnectionLost(
                f"{method}: could not reconnect to the app on port "
                f"{self._address[1]} ({e}); nothing was sent",
                sent=False) from e
        self._buffer = b""

    def _peer_closed(self):
        """Whether the app has closed this connection: it reads as ready,
        and a peek finds the end of the stream. A late answer waiting to be
        read is not a close."""
        if self._buffer:
            return False
        import select
        try:
            ready, _, _ = select.select([self.sock], [], [], 0)
            if not ready:
                return False
            return self.sock.recv(1, socket.MSG_PEEK) == b""
        except BlockingIOError:
            return False
        except OSError:
            return True

    def _drop(self):
        try:
            self.sock.close()
        except OSError:
            pass
        self.sock = None

    def close(self):
        # Closing is what the app reads as the client leaving: a call it
        # runs for as long as its client is there (a check, a solve without
        # outlive_client) is cancelled.
        #
        # The server accepts up to EIGHT clients (RemoteServer.cpp's
        # runaway-connection backstop) and drains them through ONE main-thread
        # queue, so it is execution that is serialized, not connection. An
        # earlier note here said it handled one client at a time; it does not,
        # and several agents driving several instances is the point of
        # docs/scripting/README.md#fan-out-several-agents-several-parts-one-project.
        if self.sock is not None:
            self.sock.close()

    @staticmethod
    def instances():
        """Running instances that announced themselves, newest first.

        Each is {"pid", "port", "mode": "gui"|"headless", "started"}, plus
        "owner" (the worktree that started it) when a tree did; one without
        is a human's, to read from and never mutate. An older build's
        "offscreen" instance reads as headless. The open
        project is not here — it changes while the instance runs; `ping` reports it. The app
        writes one file per open remote port under
        $XDG_STATE_HOME/lobole/instances (see src/remote/InstanceRegistry.h);
        a crash leaves the file behind, so the pid is the truth. Entries whose
        process is gone are skipped, and removed when we own them.
        """
        import os
        import pathlib
        state = os.environ.get("XDG_STATE_HOME") or os.path.expanduser(
            "~/.local/state")
        directory = pathlib.Path(state) / "lobole" / "instances"
        found = []
        for path in sorted(directory.glob("*.json")) if (
                directory.is_dir()) else []:
            try:
                info = json.loads(path.read_text())
                pid, port = info.get("pid"), info.get("port")
                # A whole pid above 0 and a port in range, as the app reads
                # them: kill(0) and kill(-1) ask about a whole process group
                # and answer "alive".
                if (not isinstance(pid, int) or isinstance(pid, bool)
                        or pid <= 0 or not isinstance(port, int)
                        or isinstance(port, bool) or not 0 < port < 65536):
                    raise ValueError("not an announcement")
                os.kill(pid, 0)  # liveness, not a signal
            except PermissionError:
                pass  # someone else's process: alive, just not ours to poke
            except (OSError, ValueError, json.JSONDecodeError):
                try:
                    path.unlink()  # stale or unreadable: it announces nothing
                except OSError:
                    pass
                continue
            if info.get("mode") == "offscreen":
                info["mode"] = "headless"  # an older build's announcement
            found.append(info)
        return sorted(found, key=lambda i: i.get("started", 0), reverse=True)

    @staticmethod
    def wait_for(port, timeout=30.0, strict=None, observer=None):
        """Connect, retrying while the app starts up."""
        deadline = time.time() + timeout
        last = None
        while time.time() < deadline:
            try:
                return Client(port, strict=strict, observer=observer)
            except OSError as e:
                last = e
                time.sleep(0.3)
        raise TimeoutError(f"Loböle not reachable on port {port}: {last}")


def method_help(call, method="", reference=None):
    """help(method) for every client: what the method does, the parameter
    keys it takes, and what it returns, from the app's own `describe` row.

    Shared by this client and the MCP server (lobole.mcp), so the
    two cannot drift into different answers. `call(name, **params)` reaches
    the app. `reference` is a client's own prose for methods it wraps,
    {method: {"doc": ..., ...}}: the MCP server passes the tool descriptions
    it keeps out of the context, and they win over the app's one-liner;
    the parameters, their types and the answer are always the app's row. An
    unknown method is refused naming close matches — the app's for its own
    methods, plus the close ones among `reference`.
    """
    reference = reference or {}
    if not method:
        # The index names every method, area by area.
        names = {n for area in call("describe")["areas"]
                 for n in area.get("methods", [])}
        return {"methods": sorted(names | set(reference)),
                "hint": "help('add_mate') for one method; describe() for "
                        "the app's areas, describe(area='enums') or "
                        "describe(area='feature_types') for its tables"}
    try:
        row = call("describe", method=method)["methods"][0]
    except Refused as e:
        # A client's own name for something that is not an RPC (the MCP
        # server's ui_action) has only its prose.
        if method in reference:
            return {"method": method, **reference[method]}
        import difflib
        near = [n for n in difflib.get_close_matches(method, sorted(reference),
                                                     n=5)
                if n not in str(e)]
        raise type(e)(str(e) + (f"; also {', '.join(near)}" if near else ""),
                      e.diagnostic) from None
    out = {"method": method,
           "doc": reference.get(method, {}).get("doc") or row.get("doc", "")}
    if row.get("params_free_form"):
        out["params_free_form"] = True
    else:
        out["params"] = row.get("params", [])
    # A typed method (docs/scripting/rpc.md#typed-contracts): each key's
    # type in words, from the same schema the server validates against.
    schema = row.get("request_schema") or {}
    if schema.get("properties"):
        from lobole.contracts import describe
        required = set(schema.get("required", []))
        out["param_types"] = {
            k: describe(s) + ("" if k in required else " (optional)")
            for k, s in schema["properties"].items()}
    for key in ("returns", "requires_part_doc"):
        if key in row:
            out[key] = row[key]
    return out


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    port = int(sys.argv[1])
    method = sys.argv[2]
    params = json.loads(sys.argv[3]) if len(sys.argv) > 3 else {}
    d = Client(port)
    try:
        print(json.dumps(d.request(method, params), indent=2))
    finally:
        d.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
