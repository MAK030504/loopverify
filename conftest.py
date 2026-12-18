import sys
from pathlib import Path

# Make src/ importable as top-level packages (datasets, labels, ...).
sys.path.insert(0, str(Path(__file__).parent / "src"))
