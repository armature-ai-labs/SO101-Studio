# Contributing to SO101-Studio

Thank you for your interest in contributing to **SO101-Studio**, created by **[Ronie Joseph](https://github.com/roniejosephv-star)** (`roniejosephv@gmail.com`) under **Armature AI Labs**.

---

## Getting Started

1. **Fork & Clone**
   ```bash
   git clone https://github.com/armature-ai-labs/SO101-Studio.git
   cd SO101-Studio
   ```

2. **Set Up Python Environment** (Python 3.11+ recommended)
   ```bash
   python3 -m venv .venv
   source .venv/bin/activate
   pip install -r requirements.txt
   ```

3. **Hardware Calibration**
   - Copy the example calibration if needed:
     ```bash
     cp config/calibration.example.json config/calibration.json
     ```
   - `config/calibration.json` is gitignored so your personal servo offsets are never overwritten or pushed.

4. **Run the Studio**
   ```bash
   python server.py
   ```
   Open [http://localhost:8080](http://localhost:8080/) in your browser.

---

## Testing Changes

Run the system verification suite before opening a pull request:
```bash
python tests/test_system.py
```

If you modify the UI or teleoperation flows, you can also run the Playwright end-to-end suite (requires Playwright Chromium):
```bash
python tests/test_playwright_e2e.py
```

---

## Pull Request Guidelines

- Keep PRs focused and well-scoped.
- Preserve existing comments/docstrings unless they are inaccurate.
- Never commit `.venv/`, `node_modules/`, `config/calibration.json`, or generated screenshots.
- Describe both **simulated (MuJoCo)** and **physical hardware (STS3215)** behavior in your PR description.
