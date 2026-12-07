# Moving Docker's data-root (only if you decide to)

> **Nothing in this repository runs any of this.** `scripts/host_preflight.sh` only *reports* free
> space. These are manual instructions for a change that affects your whole Docker installation.
> Read them completely first, and do not proceed unless you are comfortable with every step.

## Why this matters

`docker compose build` stores the image layers, build cache and containers in Docker's **data-root**
(default `/var/lib/docker`). On a machine where `/` has only ~5 GB free, the build is likely to fail
midway with "no space left on device" - and filling the root partition can destabilise the whole
system, not just Docker.

Estimated needs (**estimates, not measurements**; check with `docker image ls` after building):

| Item | Approx. size |
|---|---|
| `ros:humble-ros-base-jammy` base image | ~0.8-1.0 GB on disk |
| Gazebo Fortress + `ros_gz` + their dependencies | ~1.5-2.5 GB |
| RViz2 + Qt + Mesa | ~0.7-1.0 GB |
| Test tooling, misc. | ~0.2 GB |
| **Final image** | **~3.5-5 GB** |
| Transient build cache / downloaded packages during `docker build` | +1.5-3 GB |
| **Recommended free space where Docker stores data** | **>= 12 GB** |

The colcon build output (`build/ install/ log/`) lives in the project folder (bind mount), is
< 0.5 GB, and counts against the filesystem holding the project, not Docker's data-root.

Two ways to satisfy the requirement:

* **A (recommended): relocate the data-root to `/home`** (36 GB free in your case). Described below.
* **B: free up space on `/`** by removing things yourself. Not covered, because this project must not
  guess what is safe to delete. Never use `docker system prune` / `docker volume prune` blindly:
  they delete data of your other projects.

## What the change does and its consequences

* `data-root` is a **global** daemon setting. *All* images, containers, volumes and build cache
  of *all* your Docker projects live there.
* If you simply point `data-root` to an empty directory, your existing images/containers/volumes
  will **appear to vanish** (they are still on disk in the old location). The procedure below
  **copies** the old data to the new location first, so everything stays visible.
* The old directory is **left in place as a backup**. It does not free space on `/` until you delete
  it yourself, after you are fully satisfied (a separate decision, not part of this guide).
* Docker is **stopped** for the duration of the copy (all containers stop). Plan for downtime.
* `/home` temporarily holds a second copy of your existing Docker data (so it needs
  *existing Docker size + ~12 GB* free).
* Named volumes and your other projects' data are copied along with everything else.
  Bind mounts (paths on the host) are unaffected.
* **Ollama** is not part of this procedure and is not touched. If you run Ollama as a *Docker
  container* with a named volume, that volume is inside the data-root and gets copied like any other
  data. If Ollama runs natively (typical: `/usr/share/ollama` or `~/.ollama`), it is unrelated.

## Step 0 - Inspect (read-only)

```bash
docker info --format '{{.DockerRootDir}}'      # current data-root
sudo du -sh /var/lib/docker                     # how much data exists (can take a minute)
df -h / /home                                   # free space on both partitions
findmnt -no FSTYPE /home                        # must be ext4 or xfs (overlay2 requirement)
docker ps -a ; docker volume ls                 # note what you have, for the verification step
snap list docker 2>/dev/null                    # if this prints a line, Docker is a snap: STOP, the paths differ
cat /etc/docker/daemon.json 2>/dev/null         # existing daemon configuration (may not exist)
```

Decision check: `/home` free space must be at least `(size from du) + 12 GB`.
If Docker is installed as a **snap**, or `/home` is not ext4/xfs, stop here and ask for
instructions specific to your setup.

## Step 1 - Back up the daemon configuration

```bash
sudo cp -a /etc/docker/daemon.json /etc/docker/daemon.json.bak.$(date +%F) 2>/dev/null || true
```

## Step 2 - Stop Docker

```bash
docker ps                                       # note running containers; stop them gracefully if you prefer
sudo systemctl stop docker.socket docker
systemctl is-active docker                      # must print "inactive"
```

## Step 3 - Copy (do **not** move) the data

```bash
sudo mkdir -p /home/docker-data
sudo chmod 710 /home/docker-data
sudo rsync -aHAXS --numeric-ids --info=progress2 /var/lib/docker/ /home/docker-data/
```

`-aHAXS` preserves permissions, hard links, ACLs, xattrs and sparse files, which Docker's overlay2
storage relies on. When it finishes, compare sizes: `sudo du -sh /var/lib/docker /home/docker-data`
(they should be very close).

## Step 4 - Point Docker at the new location

Edit `/etc/docker/daemon.json` (create it if missing). **Keep any keys that already exist**; just add
`data-root`:

```json
{
  "data-root": "/home/docker-data"
}
```

If the file already contains other settings, e.g. `{"log-driver": "json-file"}`, the result must be
valid JSON with both: `{"log-driver": "json-file", "data-root": "/home/docker-data"}`.

## Step 5 - Start and verify

```bash
sudo systemctl start docker
docker info --format '{{.DockerRootDir}}'       # must print /home/docker-data
docker images ; docker ps -a ; docker volume ls # compare with what you noted in Step 0
```

Start one or two of your *existing* projects and confirm they work **before** doing anything else.

## Rollback (if anything looks wrong)

The old data was never modified, so rolling back is safe at any point:

```bash
sudo systemctl stop docker.socket docker
sudo cp -a /etc/docker/daemon.json.bak.<date> /etc/docker/daemon.json   # or remove the "data-root" line
sudo systemctl start docker
docker info --format '{{.DockerRootDir}}'       # /var/lib/docker again
```

## Not covered here (deliberately)

* Deleting `/var/lib/docker` to reclaim space on `/`. Do that only much later, only after you have
  verified every project, and only as an explicit decision of your own.
* Rootless Docker as a second daemon (a possible alternative that leaves the current daemon
  untouched). It needs extra packages installed and complicates GPU/X11 access.
