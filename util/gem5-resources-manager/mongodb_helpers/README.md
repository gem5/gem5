# Maintaining the gem5 resources catalog

Use Python 3.11 or newer with MongoDB Server 4.4 or newer. From the
`util/gem5-resources-manager` directory, install its requirements in a fresh
virtual environment. PyMongo includes `bson`.

```sh
python3 -m pip install -r requirements.txt
```

The examples use `MONGO_URI` for your MongoDB connection URI. Both commands
default to the `resources` collection in the `gem5-vision` database. Both need
permission to list collections and read the source. A missing source is an
error. Run these commands while the source is stable to avoid mixing changes
from concurrent writers.

## Copy a collection

```sh
python3 mongodb_helpers/create-new-collection.py --uri "$MONGO_URI" \
    --db_name gem5-vision --collection_name resources \
    --new_collection_name resources_copy
```

The copy preserves BSON values and generates new top-level `_id` values.
It copies documents only. Indexes and collection options stay with the
source. An empty collection produces an empty copy.

The destination must be new and writes must be acknowledged. The script
inserts batches into a temporary collection and renames it when the copy
succeeds. It needs permission to create, write, rename and drop collections
in this database.

## Export updated gem5 versions

```sh
python3 mongodb_helpers/update-gem5-versions.py --uri "$MONGO_URI" \
    --db gem5-vision --collection resources --version 26.0 \
    --category kernel --category disk-image --outfile catalog.json
```

This writes a complete JSON array without changing MongoDB. Each
`--category` **excludes** that category from the version update. Excluded
resources remain in the output. Omitting the option updates all categories.
The script appends the version only if it is absent from `gem5_versions`.

The output omits MongoDB's top-level `_id` and uses Extended JSON for BSON
values. The default output is `resources_update_gem5_versions.json`. An
existing file is replaced only after the whole export succeeds.

## Backup and import

MongoDB Database Tools provide `mongodump` for backups and `mongoimport` for
loading a JSON array. The following import targets a new collection to avoid
duplicating documents in the source.

```sh
mongodump --uri "$MONGO_URI" --db gem5-vision --collection resources
mongoimport --uri "$MONGO_URI" --db gem5-vision \
    --collection resources_updated --file catalog.json --jsonArray
```

## Tests

The manager test suite includes these helpers and uses an in-memory database
and temporary files.

```sh
python3 -m unittest discover -s test -p '*_test.py'
```
