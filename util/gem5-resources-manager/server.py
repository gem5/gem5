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

import base64
import json
import secrets
from functools import cache
from pathlib import Path
from threading import RLock
from urllib.parse import urlsplit
from uuid import uuid4

import jsonschema
import markdown
import requests
from api.client import resource_key
from api.json_client import (
    JSONClient,
    write_catalog,
)
from api.mongo_client import MongoDBClient
from api.schema import load_schema
from cryptography.exceptions import InvalidSignature
from cryptography.fernet import (
    Fernet,
    InvalidToken,
)
from cryptography.hazmat.primitives.kdf.scrypt import Scrypt
from flask import (
    Flask,
    make_response,
    redirect,
    render_template,
    request,
    session,
    url_for,
)
from pymongo.errors import PyMongoError
from werkzeug.utils import secure_filename

databases = {}
pending_uploads = {}


def editor_id():
    if "editor_id" not in session:
        session["editor_id"] = secrets.token_urlsafe(32)
    return session["editor_id"]


def database_key(alias):
    """Keep editor connections private to the browser that opened them."""
    return editor_id(), alias


def database_for(alias):
    return databases.get(database_key(alias))


# A single editor process serves the local catalogs and revision stacks.
catalog_lock = RLock()
ROOT = Path(__file__).resolve().parent
UPLOAD_FOLDER = ROOT / "database"
TEMP_UPLOAD_FOLDER = UPLOAD_FOLDER / ".tmp"
CONFIG_FILE = ROOT / "instance/config.py"
CLIENT_TYPES = ["mongodb", "json"]


app = Flask(__name__, instance_relative_config=True)


if not CONFIG_FILE.exists():
    CONFIG_FILE.parent.mkdir(exist_ok=True)
    with CONFIG_FILE.open("w+") as f:
        f.write(f"SECRET_KEY = {secrets.token_bytes(32)}")


app.config.from_pyfile(CONFIG_FILE.name)
app.config.setdefault("TRUSTED_CATALOG_HOSTS", ())
app.config.setdefault("MAX_CATALOG_BYTES", 10 * 1024 * 1024)


# Sorts keys in any serialized dict
# Default = True
# Set False to persevere JSON key order
app.json.sort_keys = False


def startup_config_validation():
    """
    Validates the startup configuration.

    Raises:
        ValueError: If the 'SECRET_KEY' is not set or is not of type 'bytes'.
    """
    if not app.secret_key:
        raise ValueError("SECRET_KEY not set")
    if not isinstance(app.secret_key, bytes):
        raise ValueError("SECRET_KEY must be of type 'bytes'")


def startup_dir_file_validation():
    """
    Validates the startup directory and file configuration.

    Creates the required directories if they do not exist.
    """
    TEMP_UPLOAD_FOLDER.mkdir(parents=True, exist_ok=True)


with app.app_context():
    startup_config_validation()
    startup_dir_file_validation()


@app.before_request
def establish_editor_session():
    editor_id()


@app.route("/")
def index():
    """
    Renders the index HTML template.

    :return: The rendered index HTML template.
    """
    return render_template("index.html")


@app.route("/login/mongodb")
def login_mongodb():
    """
    Renders the MongoDB login HTML template.

    :return: The rendered MongoDB login HTML template.
    """
    return render_template("login/login_mongodb.html")


@app.route("/login/json")
def login_json():
    """
    Renders the JSON login HTML template.

    :return: The rendered JSON login HTML template.
    """
    return render_template("login/login_json.html")


@app.route("/validateMongoDB", methods=["POST"])
def validate_mongodb():
    """
    Validates the MongoDB connection parameters and redirects to the editor route if successful.

    This route expects a POST request with a JSON payload containing an alias for the session and the listed parameters in order to validate the MongoDB instance.

    This route expects the following JSON payload parameters:
    - uri: The MongoDB connection URI.
    - collection: The name of the collection in the MongoDB database.
    - database: The name of the MongoDB database.
    - alias: The value by which the session will be keyed in `databases`.

    If the 'uri' parameter is empty, a JSON response with an error message and status code 400 (Bad Request) is returned.
    If the connection parameters are valid, the route redirects to the 'editor' route with the appropriate query parameters.

    :return: A redirect response to the 'editor' route or a JSON response with an error message and status code 400.
    """
    data = request.json
    required = ("uri", "database", "collection", "alias")
    if not isinstance(data, dict) or not all(
        isinstance(data.get(key), str) and data[key].strip()
        for key in required
    ):
        return {"error": "Missing MongoDB connection details"}, 400
    key = database_key(data["alias"])
    if key in databases:
        return {"error": "Alias already in use"}, 409
    try:
        databases[key] = MongoDBClient(
            mongo_uri=request.json["uri"],
            database_name=request.json["database"],
            collection_name=request.json["collection"],
        )
    except Exception as e:
        return {"error": str(e)}, 400
    return redirect(
        url_for("editor", alias=request.json["alias"]),
        302,
    )


def json_filename(name):
    filename = secure_filename(name or "")
    if filename != name or not filename.lower().endswith(".json"):
        raise ValueError("Expected a .json filename")
    return filename


def open_catalog(filename):
    """Reuse the active editor to preserve its revision history."""
    key = database_key(filename)
    if key in databases:
        if not isinstance(databases[key], JSONClient):
            return {"error": "Alias already in use"}, 409
    else:
        path = UPLOAD_FOLDER / filename
        if path.is_symlink() or not path.is_file():
            return {"error": "Catalog not found"}, 404
        databases[key] = next(
            (
                client
                for client in databases.values()
                if isinstance(client, JSONClient) and client.file_path == path
            ),
            None,
        ) or JSONClient(path)
    return redirect(url_for("editor", alias=filename))


def catalog_in_use(path):
    return any(
        isinstance(client, JSONClient) and client.file_path == path
        for client in databases.values()
    )


def download_catalog(url):
    """Fetch only configured HTTPS hosts, without redirects or large bodies."""
    if any(ord(character) < 33 or character == "\\" for character in url):
        raise ValueError("Invalid catalog URL")
    parsed = urlsplit(url)
    hosts = app.config["TRUSTED_CATALOG_HOSTS"]
    if (
        parsed.scheme != "https"
        or parsed.hostname not in hosts
        or parsed.username is not None
        or parsed.password is not None
        or parsed.port not in (None, 443)
    ):
        raise ValueError("Catalog URL host is not trusted")
    limit = app.config["MAX_CATALOG_BYTES"]
    with requests.get(
        url, timeout=(5, 30), stream=True, allow_redirects=False
    ) as response:
        response.raise_for_status()
        if response.is_redirect:
            raise ValueError("Catalog URL redirected")
        if int(response.headers.get("Content-Length", 0)) > limit:
            raise ValueError("Catalog exceeds size limit")
        content = bytearray()
        for chunk in response.iter_content(chunk_size=64 * 1024):
            content.extend(chunk)
            if len(content) > limit:
                raise ValueError("Catalog exceeds size limit")
        return bytes(content)


@app.route("/validateJSON", methods=["GET", "POST"])
def validate_json():
    """Validate a remote or uploaded catalog before saving any data."""
    if request.method == "GET":
        filename = json_filename(request.args.get("filename"))
        url = request.args.get("q")
        if not url:
            return {"error": "Missing URL"}, 400
        try:
            content = download_catalog(url)
        except requests.RequestException:
            return {"error": "Could not download catalog"}, 400
    else:
        upload = request.files.get("file")
        if upload is None:
            return {"error": "Missing file"}, 400
        filename = json_filename(upload.filename)
        content = upload.read(app.config["MAX_CATALOG_BYTES"] + 1)
        if len(content) > app.config["MAX_CATALOG_BYTES"]:
            return {"error": "Catalog exceeds size limit"}, 400

    resources = json.loads(content)
    with catalog_lock:
        path = UPLOAD_FOLDER / filename
        if path.is_symlink():
            return {"error": "Catalog path is a symlink"}, 400
        if path.exists():
            # Two tabs may upload different catalogs with the same name.
            pending = uuid4().hex + "-" + filename
            write_catalog(TEMP_UPLOAD_FOLDER / pending, resources)
            pending_uploads[pending] = editor_id()
            return {"conflict": pending, "filename": filename}, 409
        if database_key(filename) in databases:
            return {"error": "Alias already in use"}, 409
        write_catalog(path, resources)
        return open_catalog(filename)


@app.route("/existingJSON")
def existing_json():
    with catalog_lock:
        return open_catalog(json_filename(request.args.get("filename")))


@app.route("/existingFiles")
def get_existing_files():
    return sorted(
        path.name
        for path in UPLOAD_FOLDER.iterdir()
        if not path.is_symlink()
        and path.is_file()
        and path.suffix.lower() == ".json"
    )


@app.route("/resolveConflict", methods=["POST"])
def resolve_conflict():
    """Resolve only the upload identified by this conflict dialog."""
    pending = request.form.get("conflict", "")
    resolution = request.form.get("resolution")
    with catalog_lock:
        if pending_uploads.get(pending) != editor_id():
            return {"error": "Pending upload not found"}, 404
        source = TEMP_UPLOAD_FOLDER / pending
        if not source.is_file() or source.is_symlink():
            return {"error": "Pending upload not found"}, 404
        original = json_filename(pending.partition("-")[2])
        if resolution == "clearInput":
            source.unlink()
            pending_uploads.pop(pending)
            return "", 204
        if resolution == "openExisting":
            result = make_response(open_catalog(original))
            if result.status_code == 302:
                source.unlink()
                pending_uploads.pop(pending)
            return result
        if resolution == "newFilename":
            name = json_filename(request.form.get("filename"))
            if (UPLOAD_FOLDER / name).exists() or (
                UPLOAD_FOLDER / name
            ).is_symlink():
                return {"error": "Filename already in use"}, 409
        elif resolution == "overwrite":
            name = original
        else:
            return {"error": "Invalid resolution"}, 400
        if (UPLOAD_FOLDER / name).is_symlink():
            return {"error": "Catalog path is a symlink"}, 400
        if database_key(name) in databases or catalog_in_use(
            UPLOAD_FOLDER / name
        ):
            return {
                "error": "Log out of this catalog before replacing it"
            }, 409
        source.replace(UPLOAD_FOLDER / name)
        pending_uploads.pop(pending)
        return open_catalog(name)


@app.route("/editor")
def editor():
    """
    Renders the editor page based on the specified database type.

    This route expects a GET request with specific query parameters:
    - "alias": An optional alias for the MongoDB database.

    The function checks if the query parameters are present. If not, it returns a 404 error.

    The function determines the database type based on the instance of the client object stored in the databases['alias']. If the type is not in the
    "CLIENT_TYPES" configuration, it returns a 404 error.

    :return: The rendered editor template based on the specified database type.
    """
    if not request.args:
        return render_template("404.html"), 404
    alias = request.args.get("alias")
    database = database_for(alias)
    if database is None:
        return render_template("404.html"), 404

    client_type = ""
    if isinstance(database, JSONClient):
        client_type = CLIENT_TYPES[1]
    elif isinstance(database, MongoDBClient):
        client_type = CLIENT_TYPES[0]
    else:
        return render_template("404.html"), 404

    response = make_response(
        render_template("editor.html", client_type=client_type, alias=alias)
    )

    response.headers["Cache-Control"] = "no-cache, no-store, must-revalidate"
    response.headers["Pragma"] = "no-cache"
    response.headers["Expires"] = "0"

    return response


@app.route("/help")
def help():
    """
    Renders the help page.

    This route reads the contents of the "help.md" file located in the "static" folder and renders it as HTML using the
    Markdown syntax. The rendered HTML is then passed to the "help.html" template for displaying the help page.

    :return: The rendered help page HTML.
    """
    with (ROOT / "static/help.md").open(encoding="utf-8") as f:
        return render_template(
            "help.html", rendered_html=markdown.markdown(f.read())
        )


@app.route("/find", methods=["POST"])
def find():
    """
    Finds a resource based on the provided search criteria.

    This route expects a POST request with a JSON payload containing the alias of the session which is to be searched for the
    resource and the search criteria.

    The alias is used in retrieving the session from `databases`. If the session is not found, an error is returned.

    The Client API is used to find the resource by calling `find_resource()` on the session where the operation is
    accomplished by the concrete client class.

    The result of the `find_resource` operation is returned as a JSON response.

    :return: A JSON response containing the result of the `find_resource` operation.
    """
    alias = request.json["alias"]
    database = database_for(alias)
    if database is None:
        return {"error": "database not found"}, 400
    return database.find_resource(request.json)


@app.post("/update", defaults={"operation": "update"})
@app.post("/insert", defaults={"operation": "insert"})
@app.post("/delete", defaults={"operation": "delete"})
def edit_resource(operation):
    """Record only successful writes, using the actual previous document."""
    data = request.json
    if not isinstance(data, dict):
        return {"error": "Expected a JSON object"}, 400
    with catalog_lock:
        database = database_for(data.get("alias"))
        if database is None:
            return {"error": "database not found"}, 400
        resource = data.get("resource")
        resource_key(resource)
        if operation != "delete":
            try:
                jsonschema.Draft7Validator(get_schema()).validate(resource)
            except jsonschema.ValidationError as error:
                return {"error": error.message}, 400

        if operation == "insert":
            result = database.insert_resource(resource)
            revision = resource
        else:
            original = (
                data.get("original_resource")
                if operation == "update"
                else resource
            )
            resource_key(original)
            stored = database.find_resource(original)
            if stored != original:
                return {
                    "error": "Resource changed or missing. Reload it."
                }, 409
            if operation == "update":
                result = database.update_resource(data)
                revision = {"original_resource": resource, "resource": stored}
            else:
                result = database.delete_resource(stored)
                revision = stored
        if result["status"] not in ("Inserted", "Updated", "Deleted"):
            return {"error": result["status"]}, 409
        database._add_to_stack({"operation": operation, "resource": revision})
        return result


@app.route("/versions", methods=["POST"])
def getVersions():
    """
    Retrieves the versions of a resource based on the provided search criteria.

    This route expects a POST request with a JSON payload containing the alias of the session which contains the resource
    whose versions are to be retrieved and the search criteria.

    The alias is used in retrieving the session from `databases`. If the session is not found, an error is returned.

    The Client API is used to get the versions of a resource by calling `get_versions()` on the session where the operation is
    accomplished by the concrete client class.

    The result of the `get_versions` operation is returned as a JSON response.

    :return: A JSON response containing the result of the `get_versions` operation.
    """
    alias = request.json["alias"]
    database = database_for(alias)
    if database is None:
        return {"error": "database not found"}, 400
    return database.get_versions(request.json)


@cache
def get_schema():
    # Cache only successful downloads. An unavailable schema can be retried.
    try:
        return load_schema()
    except ValueError as error:
        raise SchemaUnavailable(str(error)) from error


class SchemaUnavailable(Exception):
    pass


@app.errorhandler(SchemaUnavailable)
def schema_unavailable(error):
    return {"error": str(error)}, 503


@app.errorhandler(ValueError)
def invalid_input(error):
    return {"error": str(error)}, 400


@app.errorhandler(OSError)
@app.errorhandler(PyMongoError)
def storage_failure(error):
    app.logger.error("Catalog operation failed (%s)", type(error).__name__)
    return {"error": "Catalog operation failed. Check the server log."}, 500


@app.route("/categories")
def get_categories():
    return get_schema()["properties"]["category"]["enum"]


@app.route("/schema")
def schema():
    return get_schema()


@app.route("/keys", methods=["POST"])
def get_fields():
    """Populate required defaults, including inherited category fields."""
    schema = get_schema()
    category = request.json.get("category")
    if category not in schema["properties"]["category"]["enum"]:
        return {"error": "Unknown resource category"}, 400
    resource = {"category": category, "id": request.json.get("id", "")}
    # Iterate the category directly to avoid unrelated oneOf alternatives.
    validator = jsonschema.Draft7Validator(schema)
    definition = schema.get("definitions", {}).get(category, {})
    for section in (schema, definition):
        for error in validator.evolve(schema=section).iter_errors(resource):
            if error.validator == "required" and not error.path:
                properties = error.schema.get("properties", {})
                for key in error.validator_value:
                    field = properties.get(key, {})
                    default = [] if field.get("type") == "array" else ""
                    resource.setdefault(key, field.get("default", default))
    return resource


@app.post("/undo", defaults={"operation": "undo"})
@app.post("/redo", defaults={"operation": "redo"})
def replay_revision(operation):
    with catalog_lock:
        database = database_for(request.json.get("alias"))
        if database is None:
            return {"error": "database not found"}, 400
        if operation == "undo":
            result = database.undo_operation()
        else:
            result = database.redo_operation()
        if result["status"] not in ("Undone", "Redone"):
            return {"error": result["status"]}, 409
        return result


@app.route("/getRevisionStatus", methods=["POST"])
def get_revision_status():
    """
    Gets the status of revision operations.

    This route expects a POST request with a JSON payload containing the alias of the session whose revision operations
    statuses is being requested.

    The alias is used in retrieving the session from `databases`. If the session is not found, an error is
    returned.

    The Client API is used to get the status of the revision operations by calling `get_revision_status()` on the
    session where the operation is accomplished by the concrete client class.

    The result of the `get_revision_status` is returned as a JSON response.

    :return: A JSON response contain the result of the `get_revision_status` operation.
    """
    alias = request.json["alias"]
    database = database_for(alias)
    if database is None:
        return {"error": "database not found"}, 400
    return database.get_revision_status()


def fernet_instance_generation(password):
    """
    Generates Fernet instance for use in Saving and Loading Session.

    Utilizes Scrypt Key Derivation Function with `SECRET_KEY` as salt value and recommended
    values for `length`, `n`, `r`, and `p` parameters. Derives key using `password`. Derived
    key is then used to initialize Fernet instance.

    :param password: User provided password
    :return: Fernet instance
    """
    return Fernet(
        base64.urlsafe_b64encode(
            Scrypt(salt=app.secret_key, length=32, n=2**16, r=8, p=1).derive(
                password.encode()
            )
        )
    )


@app.route("/saveSession", methods=["POST"])
def save_session():
    """
    Generates ciphertext of session that is to be saved.

    This route expects a POST request with a JSON payload containing the alias of the session that is to be
    saved and a password to be used in encrypting the session data.

    The alias is used in retrieving the session from `databases`. If the session is not found, an error is
    returned.

    The `save_session()` method is called to get the necessary session data from the corresponding `Client`
    as a dictionary.

    A Fernet instance, using the user provided password, is instantiated. The session data is encrypted using this
    instance. If an Exception is raised, an error response is returned.

    The result of the save_session operation is returned as a JSON response. The ciphertext is returned or an error
    message if an error occurred.

    :return: A JSON response containing the result of the save_session operation.
    """
    alias = request.json["alias"]
    database = database_for(alias)
    if database is None:
        return {"error": "database not found"}, 400
    saved_session = database.save_session()
    try:
        fernet_instance = fernet_instance_generation(request.json["password"])
        ciphertext = fernet_instance.encrypt(
            json.dumps(saved_session).encode()
        )
    except (TypeError, ValueError):
        return {"error": "Failed to Encrypt Session!"}, 400
    return {"ciphertext": ciphertext.decode()}, 200


@app.route("/loadSession", methods=["POST"])
def load_session():
    """
    Loads session from data specified in user request.

    This route expects a POST request with a JSON payload containing the encrypted ciphertext containing the session
    data, the alias of the session that is to be restored, and the password associated with it.

    A Fernet instance, using the user provided password, is instantiated. The session data is decrypted using this
    instance. If an Exception is raised, an error response is returned.

    The `Client` type is retrieved from the session data and a redirect to the appropriate login with the stored
    parameters from the session data is applied.

    The result of the load_session operation is returned either as a JSON response containing the error message
    or a redirect.

    :return: A JSON response containing the error of the load_session operation or a redirect.
    """
    alias = request.json["alias"]
    session = request.json["session"]
    try:
        fernet_instance = fernet_instance_generation(request.json["password"])
        session_data = json.loads(fernet_instance.decrypt(session))
    except (InvalidSignature, InvalidToken):
        return {"error": "Incorrect Password! Please Try Again!"}, 400
    client_type = session_data["client"]
    if client_type == CLIENT_TYPES[0]:
        key = database_key(alias)
        if key in databases:
            return {"error": "Alias already in use"}, 409
        try:
            databases[key] = MongoDBClient(
                mongo_uri=session_data["uri"],
                database_name=session_data["database"],
                collection_name=session_data["collection"],
            )
        except Exception as e:
            return {"error": str(e)}, 400

        return redirect(
            url_for("editor", type=CLIENT_TYPES[0], alias=alias),
            302,
        )
    elif client_type == CLIENT_TYPES[1]:
        return redirect(
            url_for("existing_json", filename=session_data["filename"]),
            302,
        )
    else:
        return {"error": "Invalid Client Type!"}, 409


@app.errorhandler(404)
def handle404(error):
    """
    Error handler for 404 (Not Found) errors.

    This function is called when a 404 error occurs. It renders the "404.html" template and returns it as a response with
    a status code of 404.

    :param error: The error object representing the 404 error.
    :return: A response containing the rendered "404.html" template with a status code of 404.
    """
    return render_template("404.html"), 404


@app.route("/checkExists", methods=["POST"])
def checkExists():
    """
    Checks if a resource exists based on the provided data.

    This route expects a POST request with a JSON payload containing the alias of the session in which it is to be
    determined whether a given resource exists and the necessary data for checking the existence of the resource.

    The alias is used in retrieving the session from `databases`. If the session is not found, an error is
    returned.

    The Client API is used to check the existence of the resource by calling `check_resource_exists()` on the
    session where the operation is accomplished by the concrete client class.

    The result of the `check_resource_exists` is returned as a JSON response.

    :return: A JSON response contain the result of the `check_resource_exists` operation.
    """
    alias = request.json["alias"]
    database = database_for(alias)
    if database is None:
        return {"error": "database not found"}, 400
    return database.check_resource_exists(request.json)


@app.route("/logout", methods=["POST"])
def logout():
    """
    Logs the user out of the application.

    Deletes the alias from the `databases` dictionary.

    :param alias: The alias of the database to logout from.

    :return: A redirect to the index page.
    """
    alias = request.json["alias"]
    key = database_key(alias)
    if key not in databases:
        return {"error": "database not found"}, 400
    database = databases.pop(key)
    if isinstance(database, MongoDBClient):
        database.collection.database.client.close()
    return (redirect(url_for("index")), 302)


if __name__ == "__main__":
    app.run()
