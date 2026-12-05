# Generated vectors

Generated binary streams and golden frames are not committed by default. From
the repository root, install OpenJPEG and run:

```bash
python3 tools/make_vectors.py --out vectors
```

This produces `.j2k`, OpenJPEG-decoded `.gold.ppm`, source `.ppm`, and
`manifest.json`. Small images are debug vectors, not DCI-compliant picture
essence. Keep generated data out of source control unless the team explicitly
chooses a licensing/storage policy for these artifacts.
