import argparse, time, json
from uuid import uuid4
from protocol import ROOT, FLOW, write

p = argparse.ArgumentParser()
p.add_argument(
    "session", type=lambda x: x if x == "current" else str(__import__("uuid").UUID(x))
)
p.add_argument(
    "action",
    choices=[
        "left_view",
        "status",
        "target",
        "stop",
        "center",
        "place",
        "retreat",
        *FLOW.values(),
    ],
)
p.add_argument("token", nargs="?")
p.add_argument("--goal", type=json.loads)
p.add_argument("--pixels", type=json.loads)
p.add_argument("--review", default="")
p.add_argument("--target-y", type=float, default=-0.252)
p.add_argument("--xy", type=int, nargs=2)
p.add_argument("--confirm-close")
a = p.parse_args()
if a.session == "current":
    if not (ROOT / "current").exists():
        raise SystemExit("No resident session. Run ./resident.sh")
    a.session = str(__import__("uuid").UUID((ROOT / "current").read_text().split()[1]))
path = ROOT / a.session
if not path.is_dir():
    raise SystemExit("No session")
uid = uuid4().hex
if a.action != "status":
    print("Request", uid, file=__import__("sys").stderr, flush=True)
write(path / f"{uid}.request", vars(a))
reply = path / f"{uid}.reply"
for _ in range(100 if a.action == "status" else 900):
    if reply.exists():
        response = json.loads(reply.read_text())
        print(json.dumps(response, ensure_ascii=False))
        raise SystemExit(int("error" in response))
    time.sleep(0.1)
raise SystemExit(f"No live reply. Check process and {reply} before retrying")
