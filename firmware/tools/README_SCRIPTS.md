# BalanceBot Tools

This folder contains helper scripts for collecting telemetry from the firmware
and requesting tuning advice from an LLM.

## collect_and_tune.py

Scrapes the on-device API and builds a concise prompt that includes:
- Current tuning parameters (/api/parameters)
- Recent status samples (streamed from /api/status)
- Device logs (/api/logs)
- Derived metrics (angle RMS/std, motor saturation ratio, oscillation estimate, balance ratio)

It saves all artifacts to `tools/out` by default so you (or the LLM) can
reproduce conclusions.

### Usage

- Dry-run (no LLM call), print prompt preview:

```bash
python3 tools/collect_and_tune.py --host 192.168.0.242 --no-llm
```

- Collect a longer sample and request advice (requires OPENAI_API_KEY):

```bash
export OPENAI_API_KEY=sk-... # if using OpenAI SDK
python3 tools/collect_and_tune.py --host 192.168.0.242 --sample-duration 20 --sample-rate 20
```

#### Using a .env file

You can keep secrets in a local `.env` file (not tracked by git):

```
OPENAI_API_KEY=sk-...
```

Then run:

```bash
python3 tools/collect_and_tune.py --host 192.168.0.242 --sample-duration 20 --sample-rate 20 --env-file .env
```

Note: Install optional deps first if you plan to use `.env` or OpenAI:

```bash
python3 -m pip install -r tools/requirements.txt
```

### Notes
- Works without external dependencies. If `requests` is available, it will be used; otherwise the stdlib HTTP is used.
- If `OPENAI_API_KEY` is not set, the script writes the prompt to `tools/out/prompt.txt` and prints a preview.
- The metrics are intentionally simple but sufficient to guide first-pass tuning.
