"""Finalize collection checksums after all raw writers have stopped.

Never modifies raw observations, poses, action results or pass/fail decisions.
The earlier verification-time report and its exact log prefix are preserved.
"""
import hashlib,json,sys
from pathlib import Path
for arg in sys.argv[1:]:
    output=Path(arg)
    path=output/'runtime_evidence.json'
    report=json.loads(path.read_text())
    original=output/'raw/runtime_evidence_at_verification.json'
    if not original.exists():
        original.write_bytes(path.read_bytes())
    original_report=json.loads(original.read_text())
    old_digest=original_report['raw_runtime_sha256']
    raw=(output/'raw/runtime_state_samples.jsonl').read_bytes()
    digest=hashlib.sha256(raw).hexdigest()
    prefix_hash=hashlib.sha256()
    prefix_bytes=0
    matching_prefix=None
    for line in raw.splitlines(keepends=True):
        prefix_hash.update(line)
        prefix_bytes+=len(line)
        if prefix_hash.hexdigest()==old_digest:
            matching_prefix=prefix_bytes
            break
    if matching_prefix is None:
        raise RuntimeError('Verification-time checksum does not match a raw log prefix')
    report.update(raw_runtime_sha256=digest,raw_runtime_sha256_at_verification=old_digest,
                  raw_runtime_bytes_at_verification=matching_prefix,raw_runtime_bytes_final=len(raw),
                  raw_runtime_collection_closed=True,
                  metadata_finalization='Checksum finalized from the closed raw log; original verification-time report retained under raw/')
    path.write_text(json.dumps(report,indent=2))
    print(output.name,'closed log checksum verified; original prefix',matching_prefix,'of',len(raw),'bytes')
