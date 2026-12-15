# Automatic firmware releases

Push a new version tag on the exact commit you want to build. The tagged commit must contain .github/workflows/firmware.yml. Tags on older commits without the workflow do not trigger it.

For the dashboard firmware, use the reviewed codex/tpms-wifi-ota commit until it has been merged into main. The original main sketch only supports USB installation. Always inspect the intended commit before tagging.

Example for a new bench build, assuming the working tree is clean and the version is unused:

    git fetch origin --tags
    git log -1 origin/codex/tpms-wifi-ota
    git tag -a v0.1.0-beta.2 origin/codex/tpms-wifi-ota -m "TPMS beta 2"
    git push origin refs/tags/v0.1.0-beta.2

* Use vX.Y.Z-beta.N or vX.Y.Z-rc.N for a GitHub pre-release. Any supported tag with a hyphen suffix is a pre-release. Use vX.Y.Z for a stable public release only after hardware validation. Do not move published tags.
* GitHub Actions builds the tagged code for arduino:renesas_uno:unor4wifi using Arduino CLI 1.6.0 and UNO R4 Boards 1.6.0. A dashboard build uses its included BLE fork. The legacy Scan.ino layout uses ArduinoBLE 2.1.0. A tracked Secrets.h blocks publication. Keep all private credentials out of source.
* The workflow checks image size and the RA4M1 vector table, plus the OTA marker for dashboard firmware. It creates a draft with the versioned .bin and SHA256SUMS.txt and checks both uploaded digests before publication. Existing releases are never overwritten. The workflow uses the built-in GitHub token. Only the publication job requests contents write access.
* Use Actions > Uno R4 firmware > Run workflow to test a build without publishing. The firmware artifact is retained for 14 days. Pushing changes to the workflow on main or codex/tpms-wifi-ota also runs a build-only check.
* If a job fails, inspect its logs and any draft before retrying. For transient build failures rerun the failed jobs. If a draft exists, verify the tag and assets before manually completing it or use a new version. The previous release remains available for rollback.
* Verify the downloaded binary with Get-FileHash -Algorithm SHA256 or sha256sum -c SHA256SUMS.txt. A checksum detects corruption. Only install firmware from a trusted source.
