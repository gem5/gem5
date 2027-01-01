const diffEditorContainer = document.getElementById("diff-editor");
var diffEditor;
var originalModel;
var modifiedModel;

const schemaEditorContainer = document.getElementById("schema-editor");
var schemaEditor;
var schemaModel;

const schemaButton = document.getElementById("schema-toggle");
const editingActionsButtons = Array.from(
  document.querySelectorAll("#editing-actions button")
);
var editingActionsState;

const tooltipTriggerList = document.querySelectorAll('[data-bs-toggle="tooltip"]');
tooltipTriggerList.forEach(tooltip => {
  tooltip.setAttribute("data-bs-trigger", "hover");
});
const tooltipList = [...tooltipTriggerList].map(tooltipTriggerEl => new bootstrap.Tooltip(tooltipTriggerEl));

require.config({
  paths: {
    vs: "https://cdnjs.cloudflare.com/ajax/libs/monaco-editor/0.26.1/min/vs",
  },
});
require([ "vs/editor/editor.main" ], async () => {
    originalModel = monaco.editor.createModel(`{\n}`, "json");
    modifiedModel = monaco.editor.createModel(`{\n}`, "json");
    diffEditor = monaco.editor.createDiffEditor(diffEditorContainer, {
        theme : "vs-dark",
        language : "json",
        automaticLayout : true,
    });
    diffEditor.setModel({
        original : originalModel,
        modified : modifiedModel,
    });
    try {
        const data = await catalogRequest("/schema");
        monaco.languages.json.jsonDefaults.setDiagnosticsOptions({
            trailingCommas : "error",
            comments : "error",
            validate : true,
            schemas : [
                {
                    uri : "http://json-schema.org/draft-07/schema",
                    fileMatch : [ "*" ],
                    schema : data,
                },
            ],
        });
        schemaEditor = monaco.editor.create(schemaEditorContainer, {
            theme : "vs-dark",
            language : "json",
            automaticLayout : true,
            readOnly : true,
        });
        schemaModel = monaco.editor.createModel(`{\n}`, "json");
        schemaEditor.setModel(schemaModel);
        schemaModel.setValue(JSON.stringify(data, null, 4));
        schemaEditorContainer.style.display = "none";
        const categories = document.getElementById("category");
        for (const category of data.properties.category.enum) {
            categories.add(new Option(category, category));
        }
        await loadResource();
    } catch (error) {
        showCatalogError(error);
    }
});

let clientType = document.getElementById('client-type');
clientType.textContent = clientType.textContent === "mongodb" ? "MongoDB" : clientType.textContent.toUpperCase();

const revisionButtons = [document.getElementById("undo-operation"), document.getElementById("redo-operation")];
revisionButtons.forEach(btn => {
  btn.disabled = true;
});

const editorGroupIds = [];
document.querySelectorAll(".editorButtonGroup button, .revisionButtonGroup button")
  .forEach(btn => {
    editorGroupIds.push(btn.id);
  });

function showCatalogError(error)
{
    appendAlert("Catalog error", "catalogError", error.message, "danger");
}

async function catalogRequest(url, payload)
{
    const options = payload ? {
        method : "POST",
        headers : {"Content-Type" : "application/json"},
        body : JSON.stringify({
            ...payload,
            alias : document.getElementById("alias").innerText,
        }),
    }
                            : {};
    const response = await fetch(url, options);
    const result = await response.json();
    if (!response.ok)
        throw new Error(result.error || "Catalog request failed");
    return result;
}

const resourceId = document.getElementById("id");
const versionSelect = document.getElementById("version-dropdown");
let loadedId;

async function loadResource(version)
{
    const id = resourceId.value;
    const category = document.getElementById("category");
    const versions = await catalogRequest("/versions", {id});
    const selected = versions.find(v => v.resource_version === version);
    const current = selected || versions[0];
    const data =
        current
            ? await catalogRequest(
                  "/find", {id, resource_version : current.resource_version})
            : await catalogRequest("/keys", {id, category : category.value});
    if (data.exists === false)
        throw new Error("Resource changed. Search again.");

    loadedId = id;
    versionSelect.replaceChildren();
    for (const item of versions) {
        versionSelect.add(
            new Option(item.resource_version, item.resource_version));
    }
    if (current) {
        versionSelect.value = data.resource_version;
        category.value = data.category;
    } else {
        versionSelect.add(new Option("Latest", "Latest"));
    }
    const text = JSON.stringify(data, null, 4);
    originalModel.setValue(text);
    modifiedModel.setValue(text);
    document.getElementById("add_new_resource").disabled = !!current;
    for (const button of ["add_version", "delete", "update"]) {
        document.getElementById(button).disabled = !current;
    }
}

// Refresh the editor only after a successful write. Keep rejected edits
// visible so the user can fix the problem and retry.
async function runAction(event, action)
{
    event.preventDefault();
    if (!modifiedModel)
        return;
    closeSchema();
    toggleInteractables(true);
    diffEditor.updateOptions({readOnly : true});
    try {
        await action();
    } catch (error) {
        showCatalogError(error);
    } finally {
        toggleInteractables(false, editorGroupIds, () => {
            diffEditor.updateOptions({readOnly : false});
            updateRevisionBtnsDisabledAttr();
        });
    }
}

function find(event)
{
    return runAction(event, () => loadResource(resourceId.value === loadedId
                                                   ? versionSelect.value
                                                   : undefined));
}

function writeResource(event, operation)
{
    return runAction(event, async () => {
        const original = JSON.parse(originalModel.getValue());
        const resource = operation === "delete"
                             ? original
                             : JSON.parse(modifiedModel.getValue());
        const payload = {resource};
        if (operation === "update")
            payload.original_resource = original;
        await catalogRequest("/" + operation, payload);
        resourceId.value = resource.id;
        await loadResource(resource.resource_version);
    });
}

function update(event)
{
    return writeResource(event, "update");
}

function addNewResource(event)
{
    return writeResource(event, "insert");
}

function addVersion(event)
{
    return writeResource(event, "insert");
}

function deleteRes(event)
{
    return writeResource(event, "delete");
}

window.onload = checkExistingSavedSession;

const myModal = new bootstrap.Modal("#ConfirmModal", {
  keyboard: false,
});

let confirmButton = document.getElementById("confirm");

function showModal(event, callback) {
  event.preventDefault();
  myModal.show();
  confirmButton.onclick = () => {
    callback(event);
    myModal.hide();
  };
}

let editorTitle = document.getElementById("editor-title");

function showSchema() {
  if (diffEditorContainer.style.display !== "none") {
    diffEditorContainer.style.display = "none";
    schemaEditorContainer.classList.add("editor-sizing");
    schemaEditor.setPosition({ column: 1, lineNumber: 1 });
    schemaEditor.revealPosition({ column: 1, lineNumber: 1 });
    schemaEditorContainer.style.display = "block";

    editingActionsState = editingActionsButtons.map(
      (button) => button.disabled
    );

    editingActionsButtons.forEach((btn) => {
      btn.disabled = true;
    });

    editorTitle.children[0].style.display = "none";
    editorTitle.children[1].textContent = "Schema (Read Only)";

    schemaButton.textContent = "Close Schema";
    schemaButton.onclick = closeSchema;
  }
}

function closeSchema() {
  if (schemaEditorContainer.style.display !== "none") {
    schemaEditorContainer.style.display = "none";
    diffEditorContainer.style.display = "block";

    editingActionsButtons.forEach((btn, i) => {
      btn.disabled = editingActionsState[i];
    });

    editorTitle.children[0].style.display = "unset";
    editorTitle.children[1].textContent = "Edited";

    schemaButton.textContent = "Show Schema";
    schemaButton.onclick = showSchema;
  }
}

const saveSessionBtn = document.getElementById("saveSession");
saveSessionBtn.disabled = true;

let password = document.getElementById("session-password");
password.addEventListener("input", () => {
  saveSessionBtn.disabled = password.value === "";
});

function showSaveSessionModal() {
  const saveSessionModal = new bootstrap.Modal(document.getElementById('saveSessionModal'), {
    focus: true, keyboard: false
  });
  saveSessionModal.show();
}

function saveSession() {
  alias = document.getElementById("alias").innerText;

  bootstrap.Modal.getInstance(document.getElementById("saveSessionModal")).hide();

  let preserveDisabled = [];
  document.querySelectorAll(".editorButtonGroup button, .revisionButtonGroup button")
    .forEach(btn => {
      btn.disabled === true ? preserveDisabled.push(btn.id) : null;
    });

  toggleInteractables(true);

  fetch("/saveSession", {
    method: "POST",
    headers: {
      "Content-Type": "application/json",
    },
    body: JSON.stringify({
      alias: alias,
      password: document.getElementById("session-password").value
    }),
  })
    .then((res) => {
      document.getElementById("saveSessionForm").reset();

      toggleInteractables(false, preserveDisabled);

      res.json()
        .then((data) => {
          if (res.status === 400) {
            appendAlert('Error!', 'saveSessionError', `${data["error"]}`, 'danger');
            return;
          }

          let sessions = JSON.parse(localStorage.getItem("sessions")) || {};
          sessions[alias] = data["ciphertext"];
          localStorage.setItem("sessions", JSON.stringify(sessions));

          document.getElementById("showSaveSessionModal").innerText = "Session Saved";
          checkExistingSavedSession();
        })
    })
}

function executeRevision(event, operation) {
    if (!["undo", "redo"].includes(operation))
        return;
    return runAction(event, async () => {
        await catalogRequest("/" + operation, {});
        await loadResource(versionSelect.value);
    });
}

async function updateRevisionBtnsDisabledAttr()
{
    try {
        const data = await catalogRequest("/getRevisionStatus", {});
        revisionButtons[0].disabled = data.undo;
        revisionButtons[1].disabled = data.redo;
    } catch (error) {
        showCatalogError(error);
    }
}

async function logout()
{
    toggleInteractables(true);
    try {
        const response = await fetch("/logout", {
            method : "POST",
            headers : {"Content-Type" : "application/json"},
            body : JSON.stringify(
                {alias : document.getElementById("alias").innerText}),
        });
        if (!response.ok)
            throw new Error((await response.json()).error);
        window.location = response.url;
    } catch (error) {
        showCatalogError(error);
        toggleInteractables(false, editorGroupIds);
    }
}

function checkExistingSavedSession() {
  document.getElementById("existing-session-warning").style.display =
    document.getElementById("alias").innerText in JSON.parse(localStorage.getItem("sessions") || "{}")
      ? "flex"
      : "none";
}

document.getElementById("close-save-session-modal").addEventListener("click", () => {
  document.getElementById("saveSessionModal").querySelector("form").reset();
  saveSessionBtn.disabled = password.value === "";
});
