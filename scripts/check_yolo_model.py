import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
weights = ROOT / "YOLO" / "models" / "weights" / "best.pt"
if not weights.exists():
    weights = ROOT / "models" / "weights" / "best.pt"

print(f"weights={weights}")
if not weights.exists():
    print("ERROR: best.pt 파일을 찾지 못했습니다.")
    sys.exit(2)

try:
    import numpy as np
    from ultralytics import YOLO
except Exception as exc:
    print(f"ERROR: YOLO 의존성 import 실패: {exc}")
    print("먼저 scripts\\install_runtime_deps.ps1 를 실행하세요.")
    sys.exit(3)

model = YOLO(str(weights))
print(f"task={model.task}")
print(f"names={model.names}")

# RTX 50 계열에서 현재 PyTorch CUDA 커널이 맞지 않을 수 있으므로 검증은 CPU로 수행한다.
result = model(np.zeros((640, 640, 3), dtype=np.uint8), conf=0.35, verbose=False, device="cpu")
print(f"cpu_inference_ok results={len(result)}")
