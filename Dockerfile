# PROJECT ATLAS — Candidate Workspace Container (CPU-only, No GPU Required)
FROM node:22-slim

WORKDIR /workspace/project-atlas

COPY package.json package-lock.json* ./
RUN npm ci --omit=optional || npm install

COPY . .
RUN npm run build

EXPOSE 5173

# Serves the built Three.js dashboard + local API on :5173.
# Candidates can also run headless CLI commands via `docker exec`.
CMD ["npm", "run", "preview"]
