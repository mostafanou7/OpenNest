# opennest_web

ASP.NET Core prototype for running OpenNest from a browser.

Current import scope matches `opennest_console`: SVG files must contain closed polygon rings as
`<polyline points="x,y ...">`. Later DXF and 3DM support should enter through a converter layer that
produces the same plain polygon-ring model before calling the nesting engines.

## Run

```powershell
dotnet run --project src/opennest_web/opennest_web.csproj -c Release --urls http://localhost:5088
```

Open `http://localhost:5088`.

## Notes

- `collision` uses `nest_physics.dll`, which is already present under `src/opennest_2`.
- `nfp` requires `nfp_nest.dll`. Build the native engine first:

```powershell
cmake -S . -B build -A x64
cmake --build build --config Release
dotnet build src/opennest_web/opennest_web.csproj -c Release
```

## Docker / AWS

The repository root contains a Linux multi-stage `Dockerfile` that builds both native engines as
`.so` libraries, publishes this web app, and runs it on port `8080`.

Build locally:

```powershell
docker build --platform linux/amd64 -t opennest-web .
docker run --rm -p 8080:8080 opennest-web
```

AWS ECS Fargate deployment files are under `deploy/aws/`.
