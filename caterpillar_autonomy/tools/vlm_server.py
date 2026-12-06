#!/usr/bin/env python3
"""VLM hint server for the laptop (the rover / Jetson asks it over the LAN). See autonomy/ai/vlm_server.py and AI_LAN.md.

    python tools/vlm_server.py                        # laptop only: 127.0.0.1:8770, model from ai.server.backend (ollama:qwen2.5vl:3b)
    python tools/vlm_server.py --host 0.0.0.0         # reachable from the LAN: NO authentication, only on a network you trust
    python tools/vlm_server.py --backend mock         # no model: canned answers (plumbing test)
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from autonomy.ai.backends import make_backend  # noqa: E402
from autonomy.ai.vlm_server import HintService, VlmServer, server_config  # noqa: E402
from autonomy.config import load_config  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host")
    ap.add_argument("--port", type=int)
    ap.add_argument("--backend", help="ollama:<model> | florence:base | mock (default: ai.server.backend)")
    ap.add_argument("--no-warmup", action="store_true")
    a = ap.parse_args()
    cfg_ai = load_config(profile="hardware")["ai"]
    sc = server_config(cfg_ai)
    for k in ("host", "port", "backend"):
        if getattr(a, k) is not None:
            sc[k] = getattr(a, k)
    if a.no_warmup:
        sc["warmup"] = False
    be = make_backend(sc["backend"], dict(cfg_ai, timeout_s=sc["model_timeout_s"]))
    srv = VlmServer(HintService(be, cfg_ai, sc))
    print(f"VLM hint server on http://{sc['host']}:{srv.port}  backend {be.describe()}  (GET /health, POST /hint)", flush=True)
    if sc["host"] not in ("127.0.0.1", "localhost", "::1"):
        print("WARNING: listening beyond this computer; the server has no authentication.", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
