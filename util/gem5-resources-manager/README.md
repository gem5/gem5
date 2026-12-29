# gem5 Resources Manager

Use the editor for individual versions in a JSON catalog or MongoDB.
The [CLI](#cli-tool) handles lookups, backups, restores and conversion of
legacy catalogs. The [MongoDB helpers](../helper_scripts_for_mongodb/README.md)
copy a collection or export a catalog with updated gem5 compatibility.

## Setup

From this directory, use Python 3.11 or newer in a virtual environment.

```sh
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
python3 server.py
```

Open <http://127.0.0.1:5000>. The editor is a local, single-user tool.
Use one server process. MongoDB connections are shared between tabs in the
same browser session. Open local JSON catalogs and their revision history
are shared between browsers that can reach the server. State is held in memory.
Log out before replacing a catalog.

The editor and converter use the [published resource schema][schema].
To use a local copy, set `GEM5_RESOURCE_SCHEMA` to its path before
starting the command. The editor caches a successful load until restart.
The web interface still loads Monaco and Bootstrap from CDNs.

[schema]: https://resources.gem5.org/gem5-resources-schema.json

## Selecting a database

### JSON file

Upload a JSON array, load a remote URL or reopen a file under `database/`.
Remote loading is disabled until `TRUSTED_CATALOG_HOSTS` is set in
`instance/config.py`, for example
`TRUSTED_CATALOG_HOSTS = ("resources.gem5.org",)`. Only HTTPS URLs on those
hosts are accepted; redirects are rejected. Uploads and downloads have a
10 MiB limit, configurable with `MAX_CATALOG_BYTES` in the same file.
An empty array (`[]`) starts a new catalog. Each entry must have a unique
combination of `id` and `resource_version`. Loading a catalog checks these
keys, so you can open older entries and correct their metadata.

Edits change the server's copy under `database/`. The original upload or
remote file stays unchanged. When names collide, choose the existing file,
rename the upload, explicitly overwrite the closed catalog or clear the
input. The editor saves each successful change to disk.

### MongoDB

Enter the URI, database, existing collection and a unique alias. Writes
must be acknowledged. Changes go directly to the collection. Back up
the collection first and avoid concurrent edits. A unique compound index
on `id` and `resource_version` is needed to enforce uniqueness across
independent writers.

## Editing resources

1. Enter the resource ID, choose a category for a new entry and click
   **Find**. The latest version is selected by default. To load another
   version, select it and click **Find** again.
2. Edit the modified pane. **Update** preserves the ID and version.
   **Add New Version** inserts a separate entry after you change the
   version. **Delete** removes the selected version.
3. **Show Schema** displays the validation rules. The server validates new
   and updated records. Rejected writes leave edits visible for correction.
   **Undo** and **Redo** operate on successful edits in this session.

# CLI tool

Run `python3 gem5_resource_cli.py --help` to list commands. Pass database
options before the command. For example, `-d gem5-vision -c versions_test`
selects the default database and collection. Set `MONGO_URI` in the
environment or a local `.env` file for MongoDB commands. An explicit
`--uri` takes precedence.

## create_resources_json

Convert a legacy gem5-resources catalog from GitHub into a flat JSON
array. This command needs network access but does not connect to MongoDB.

```bash
python3 gem5_resource_cli.py create_resources_json -v 22.1 -o converted.json
```

`--version` selects the input catalog (`dev` by default, `22.1`, `22.0` or
`21.2`). The converter preserves the original migration defaults of
`23.0` for gem5 compatibility and `1.0.0` for each resource version.
Check those values before publishing. The converter scans the current
gem5 checkout for code examples. Use `--source` to scan a different tree.
It validates each entry against the same schema as the editor before
replacing the output file (default `resources.json`).

## restore_backup

**This replaces the target collection.** Back it up and pause writes
first. Try restoring to a separate collection before replacing the original.

```bash
python3 gem5_resource_cli.py -c restored_copy restore_backup -f resources.json
```

The input must be a nonempty JSON array with unique `id` and
`resource_version` pairs. The restore stages the records in a temporary
collection with the target's collection options and regular indexes.
Only after insertion succeeds does it
[rename the collection](https://www.mongodb.com/docs/manual/reference/command/renamecollection/)
over the target. This requires acknowledged writes and permission to
read metadata, create indexes and collections, and rename and drop
collections. Use this command for ordinary unsharded resource collections.
Replacing the collection interrupts active cursors and change streams.

## backup_mongodb

Export resource metadata to a JSON file. This omits MongoDB's top-level
`_id` values, collection configuration, indexes and resource payloads.
An empty collection or duplicate resource versions cause an error and
leave any previous backup intact.

```bash
python3 gem5_resource_cli.py -c versions_test backup_mongodb -f resources.json
```

## get_resource

Fetch one version as a JSON object. Omit `-v` to get all matching versions
as a JSON array, newest first. A missing resource produces a nonzero exit
status and a message on standard error.

```bash
python3 gem5_resource_cli.py get_resource -i x86-ubuntu-18.04-img -v 1.0.0
```

# Testing

Run the editor, client and CLI tests from this directory. They use local
schema fixtures, temporary files and in-memory MongoDB collections.

```sh
python3 -m unittest discover -s test -p '*_test.py'
```
