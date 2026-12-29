function handleMongoDBLogin(event) {
  event.preventDefault();
  const activeTab = document.getElementById("mongodb-login-tabs").querySelector(".nav-link.active").getAttribute("id");

  activeTab === "enter-uri-tab" ? handleEnteredURI() : handleGenerateURI();

  return;
}

function handleEnteredURI() {
  const uri = document.getElementById('uri').value;
  const collection = document.getElementById('collection').value;
  const database = document.getElementById('database').value;
  const alias = document.getElementById('alias').value;
  const emptyInputs = [{ type: "Alias", value: alias }, { type: "Collection", value: collection }, { type: "Database", value: database }, { type: "URI", value: uri }];
  let error = false;

  for (let i = 0; i < emptyInputs.length; i++) {
    if (emptyInputs[i].value === "") {
      appendAlert("Error", `${emptyInputs[i].type}`, `Cannot Proceed Without ${emptyInputs[i].type} Value!`, 'danger');
      error = true;
    }
  }

  if (error) {
    return;
  }

  handleMongoURLFetch(uri, collection, database, alias);
}

function handleGenerateURI() {
  const connection = document.getElementById('connection').checked;
  const username = document.getElementById('username').value;
  const password = document.getElementById('password').value;
  const collection = document.getElementById('collectionGenerate').value;
  const database = document.getElementById('databaseGenerate').value;
  const host = document.getElementById('host').value;
  const alias = document.getElementById('aliasGenerate').value;
  const options = document.getElementById('options').value.split(",");
  let generatedURI = "";
  const emptyInputs = [{ type: "Alias", value: alias }, { type: "Host", value: host }, { type: "Collection", value: collection }, { type: "Database", value: database }];
  let error = false;

  for (let i = 0; i < emptyInputs.length; i++) {
    if (emptyInputs[i].value === "") {
      appendAlert("Error", `${emptyInputs[i].type}`, `Cannot Proceed Without ${emptyInputs[i].type} Value!`, 'danger');
      error = true;
    }
  }

  if (error) {
    return;
  }

  generatedURI = connection ? "mongodb+srv://" : "mongodb://";
  if (username && password) {
    generatedURI += `${encodeURIComponent(username)}:${encodeURIComponent(password)}@`;
  }

  generatedURI += host;

  if (options.length) {
    generatedURI += `/?${options.join("&")}`;
  }

  handleMongoURLFetch(generatedURI, collection, database, alias);
}

function handleMongoURLFetch(uri, collection, database, alias) {
  toggleInteractables(true);

  fetch("/validateMongoDB",
    {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json'
      },
      body: JSON.stringify({
        uri: uri,
        collection: collection,
        database: database,
        alias: alias
      })
    })
    .then((res) => {
      toggleInteractables(false);

      if (!res.ok) {
        res.json()
          .then(error => {
            appendAlert('Error!', 'mongodbValidationError', `${error.error}`, 'danger');
          });
        return;
      }

      res.redirected ? window.location = res.url : appendAlert('Error!', 'invalidRes', 'Invalid Server Response!', 'danger');
    })
}

const conflictDialog = document.getElementById("conflictResolutionModal");

function jsonFilename(id)
{
    const name = document.getElementById(id).value.trim();
    if (!name)
        throw new Error("Enter a filename.");
    return /\.json$/i.test(name) ? name : name + ".json";
}

async function handleJSONLogin(event)
{
    event.preventDefault();
    const tab = document.querySelector("#json-login-tabs .nav-link.active");
    toggleInteractables(true);
    try {
        let response;
        if (tab.id === "existing-tab") {
            const filename =
                document.getElementById("existing-dropdown").value;
            const params = new URLSearchParams({filename});
            response = await fetch("/existingJSON?" + params);
        } else if (tab.id === "remote-tab") {
            const q = document.getElementById("jsonRemoteURL").value.trim();
            if (!q)
                throw new Error("Enter a URL.");
            const filename = jsonFilename("remoteFilename");
            response = await fetch("/validateJSON?" +
                                   new URLSearchParams({q, filename}));
        } else {
            const file = document.getElementById("jsonFile").files[0];
            if (!file)
                throw new Error("Choose a JSON file.");
            const body = new FormData();
            body.append("file", file);
            response = await fetch("/validateJSON", {method : "POST", body});
        }

        if (response.ok && response.redirected) {
            window.location = response.url;
            return;
        }
        const result = await response.json();
        if (!result.conflict)
            throw new Error(result.error);
        conflictDialog.dataset.conflict = result.conflict;
        document.getElementById("header-filename").textContent =
            result.filename;
        document.getElementById("conflict-error").textContent = "";
        bootstrap.Modal.getOrCreateInstance(conflictDialog).show();
    } catch (error) {
        appendAlert("Cannot open catalog", "catalogError", error.message,
                    "danger");
    } finally {
        toggleInteractables(false);
    }
}

async function saveConflictResolution()
{
    const selected = conflictDialog.querySelector("input:checked");
    if (!selected)
        return;
    const resolution = selected.id;
    const body = new URLSearchParams({
        resolution,
        conflict : conflictDialog.dataset.conflict,
    });
    const confirm = document.getElementById("confirm");
    confirm.disabled = true;
    try {
        if (resolution === "newFilename") {
            body.set("filename", jsonFilename("updatedFilename"));
        }
        const response =
            await fetch("/resolveConflict", {method : "POST", body});
        if (!response.ok)
            throw new Error((await response.json()).error);
        if (response.redirected) {
            window.location = response.url;
        } else if (response.status === 204) {
            for (const id of ["jsonFile", "remoteFilename", "jsonRemoteURL"]) {
                document.getElementById(id).value = "";
            }
            bootstrap.Modal.getInstance(conflictDialog).hide();
        }
    } catch (error) {
        document.getElementById("conflict-error").textContent = error.message;
    } finally {
        confirm.disabled = false;
    }
}

window.onload = () => {
  if (window.location.pathname === "/login/json") {
    fetch('/existingFiles', {
      method: 'GET',
    })
      .then((res) => res.json())
      .then((data) => {
        let select = document.getElementById("existing-dropdown");
        if (data.length === 0) {
          data = ["No Existing Files"];
        }
        data.forEach((files) => {
          let option = document.createElement("option");
          option.value = files;
          option.textContent = files;
          select.appendChild(option);
        });
      });
  }
}
