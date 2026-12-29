# Help

## Load Previous Session
Retrieves list of saved sessions from browser localStorage.
If found, displays list, can select a session to restore, and if entered password is correct session is restored and redirects to editor.

## MongoDB
Set up editor view for MongoDB Instance.

### Login: Enter URI
Utilize if the MongoDB connection string is known.

#### Fields:
  - URI: [MongoDB](https://www.mongodb.com/docs/manual/reference/connection-string/)

#### Additional Fields:
  - Collection: Specify collection in MongoDB instance to retrieve
  - Database: Specify database in MongoDB instance to retrieve
  - Alias: Choose a unique name for this connection.

### Login: Generate URI
Provides method to generate MongoDB URI connection string if it is not known or to supply with additional parameters.

#### Fields:

  - Connection: Specify connection mode, Standard or DNS Seed List, as defined by [MongoDB](https://www.mongodb.com/docs/manual/reference/connection-string/)
  - Username: Optional.
  - Password: Optional.
  - Host: Specify host/list of hosts for instance
  - Retry Writes: Allow MongoDB to retry a write to database once if they fail the first time
  - Write Concern: Determines level of acknowledgement required from database for write operations, specifies how many nodes must acknowledge the operation before it is considered successful. (Currently set to majority)
  - Options: Optional. Additional parameters that can be set when connecting to the instance

#### Additional Fields:
  - Collection: Specify collection in MongoDB instance to retrieve
  - Database: Specify database in MongoDB instance to retrieve
  - Alias: Choose a unique name for this connection.

## JSON

Open an existing catalog, upload a JSON array or load a URL. Changes apply
to the local copy under `database/`. Log out before overwriting a catalog.
Choose a new filename to keep both versions of the file.
URL loading requires a trusted HTTPS host configured by the server operator.

## Editor

Enter a resource ID and click **Find**. The editor shows the newest version
first. Select another version and click **Find** again to load it.

- **Add New Resource** creates a resource for a new ID.
- **Add New Version** saves a separate record with a new version.
- **Update** changes the current record without changing its ID or version.
- **Delete** removes the selected version.
- **Undo** and **Redo** apply to successful changes in this session.
- **Show Schema** displays the rules for new or updated records.
- **Save Session** stores the connection details in the browser.
- **Logout** closes the editor and clears its undo history.
