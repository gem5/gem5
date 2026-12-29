# Copyright (c) 2023 The Regents of the University of California
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are
# met: redistributions of source code must retain the above copyright
# notice, this list of conditions and the following disclaimer;
# redistributions in binary form must reproduce the above copyright
# notice, this list of conditions and the following disclaimer in the
# documentation and/or other materials provided with the distribution;
# neither the name of the copyright holders nor the names of its
# contributors may be used to endorse or promote products derived from
# this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
# A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
# OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
# LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
# DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
# THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

import json
from contextlib import ExitStack

import pymongo
from api.client import (
    Client,
    resource_key,
    version_key,
)
from bson import json_util
from pymongo import MongoClient
from pymongo.errors import (
    ConfigurationError,
    ConnectionFailure,
    DuplicateKeyError,
)


class DatabaseConnectionError(Exception):
    "Raised for failure to connect to MongoDB client"

    pass


class MongoDBClient(Client):
    def __init__(self, mongo_uri, database_name, collection_name):
        super().__init__()
        self.mongo_uri = mongo_uri
        self.collection_name = collection_name
        self.database_name = database_name
        self.collection = self._get_database(
            mongo_uri, database_name, collection_name
        )

    def _get_database(
        self,
        mongo_uri: str,
        database_name: str,
        collection_name: str,
    ) -> pymongo.collection.Collection:
        """Return the requested collection, closing failed connections."""
        try:
            with ExitStack() as cleanup:
                client = MongoClient(mongo_uri)
                cleanup.callback(client.close)
                if not client.write_concern.acknowledged:
                    raise DatabaseConnectionError(
                        "The editor requires acknowledged writes"
                    )
                client.admin.command("ping")
                if database_name not in client.list_database_names():
                    raise DatabaseConnectionError("Database Does not Exist!")

                database = client[database_name]
                if collection_name not in database.list_collection_names():
                    raise DatabaseConnectionError("Collection Does not Exist!")

                collection = database[collection_name]
                cleanup.pop_all()
                return collection
        except ConnectionFailure as error:
            raise DatabaseConnectionError(
                "Could not connect to MongoClient with given URI!"
            ) from error
        except ConfigurationError as error:
            raise DatabaseConnectionError(error) from error

    @staticmethod
    def _filter(resource: dict) -> dict:
        resource_id, version = resource_key(resource)
        return {"id": resource_id, "resource_version": version}

    def find_resource(self, query: dict) -> dict:
        if query.get("resource_version") in (None, "", "Latest"):
            matches = self.collection.find({"id": query["id"]}, {"_id": 0})
            result = max(matches, key=version_key, default=None)
        else:
            result = self.collection.find_one(self._filter(query), {"_id": 0})
        if result is None:
            return {"exists": False}
        return json.loads(json_util.dumps(result))

    def _replace_resource(self, resource: dict) -> dict:
        result = self.collection.replace_one(self._filter(resource), resource)
        if not result.matched_count:
            return {"status": "Resource does not exist"}
        return {"status": "Updated"}

    def get_versions(self, query: dict) -> list[dict]:
        versions = self.collection.find(
            {"id": query["id"]}, {"resource_version": 1, "_id": 0}
        )
        return sorted(versions, key=version_key, reverse=True)

    def delete_resource(self, query: dict) -> dict:
        result = self.collection.delete_one(self._filter(query))
        if not result.deleted_count:
            return {"status": "Resource does not exist"}
        return {"status": "Deleted"}

    def insert_resource(self, query: dict) -> dict:
        # A pre-existing (id, resource_version) must remain unchanged even
        # if the submitted document has a different MongoDB _id.
        try:
            result = self.collection.update_one(
                self._filter(query), {"$setOnInsert": query}, upsert=True
            )
        except DuplicateKeyError:
            return {"status": "Resource already exists"}
        if result.matched_count:
            return {"status": "Resource already exists"}
        return {"status": "Inserted"}

    def check_resource_exists(self, query: dict) -> dict:
        match = self.collection.find_one(self._filter(query), {"_id": 1})
        return {"exists": match is not None}

    def save_session(self) -> dict:
        """
        This function saves the client session to a dictionary.
        :return: A dictionary containing the client session.
        """
        session = {
            "client": "mongodb",
            "uri": self.mongo_uri,
            "database": self.database_name,
            "collection": self.collection_name,
        }
        return session
