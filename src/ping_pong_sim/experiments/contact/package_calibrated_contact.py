"""Package reproducible evidence only after final regression verification."""

import hashlib, json, re, shutil, zipfile
from pathlib import Path

ROOT = Path('reports/calibrated-contact-2026-12-01')
OUT = Path('results/deliverables/calibrated-contact-2026-12-01')


def main():
    log = (ROOT / 'final-regression.txt').read_text()
    assert 'passed' in log and not re.search(r'\b[1-9][0-9]* failed\b', log) and '[100%]' in log, (
        'Final regression must finish cleanly'
    )
    audit = json.loads((ROOT / 'final-audit.json').read_text())
    assert (
        audit['test_contacts_checked'] == 1000
        and audit['controller_traces_checked'] == 162
        and audit['world_hashes_match']
    )
    assert json.loads((ROOT / 'render-verification.json').read_text())['browserErrors'] == []
    files = []
    for base in (
        'src',
        'tests',
        'reports/calibrated-contact-2026-12-01',
        'reports/calibrated-controller-2026-12-01',
    ):
        files.extend(
            p
            for p in Path(base).rglob('*')
            if p.is_file()
            and '__pycache__' not in p.parts
            and p.suffix != '.pyc'
            and p.name != 'delivery-manifest.json'
        )
    files.extend(Path('tools').rglob('*.cjs'))
    files.extend(
        Path(p)
        for p in (
            'pyproject.toml',
            'README.md',
            'AGENTS.md',
            'docs/reference/contact-calibration-protocol.md',
            'tools/validation/reports/export_contact_report.cjs',
        )
    )
    files = sorted(set(files))
    manifest = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    (ROOT / 'delivery-manifest.json').write_text(json.dumps(manifest, indent=2))
    OUT.mkdir(exist_ok=True, parents=True)
    pdf = OUT / 'calibrated-contact-report.pdf'
    shutil.copy2(ROOT / 'calibrated-contact-report.pdf', pdf)
    archive = OUT / 'calibrated-contact-code-data.zip'
    with zipfile.ZipFile(archive, 'w', zipfile.ZIP_DEFLATED) as z:
        for p in files:
            z.write(p, str(p))
        z.write(ROOT / 'delivery-manifest.json', str(ROOT / 'delivery-manifest.json'))
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None
        for path, digest in manifest.items():
            assert hashlib.sha256(z.read(path)).hexdigest() == digest
    assert (
        hashlib.sha256(pdf.read_bytes()).hexdigest()
        == manifest[str(ROOT / 'calibrated-contact-report.pdf')]
    )
    print(
        json.dumps(
            dict(
                files=len(files),
                pdf=str(pdf),
                pdf_bytes=pdf.stat().st_size,
                archive=str(archive),
                archive_bytes=archive.stat().st_size,
                archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),
            ),
            indent=2,
        )
    )


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    main()
