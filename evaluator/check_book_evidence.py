import json,sys
from pathlib import Path
source=Path(sys.argv[1])/'Input Materials/robot_book_task_ros2'
sys.path.insert(0,str(source))
from robot_book_task.evidence_checks import check_evidence
print(json.dumps(check_evidence(sys.argv[2]),indent=2))
