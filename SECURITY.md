# Security Policy

## Supported Versions

| Version | Supported |
| :--- | :--- |
| `0.1.x` | Yes |

## Security Architecture

`urdf-xray` frequently inspects untrusted third-party URDF robot descriptions downloaded from CAD exporters, datasets, or pull requests. To make inspection safe by default:

1. **XXE & Billion-Laughs XML Bomb Mitigation**:
   - Before invoking `xml.etree.ElementTree.fromstring`, `urdf_xray.parser` enforces a hard `10 MiB` payload size ceiling (`MAX_URDF_BYTES`) and explicitly rejects any XML input containing `<!DOCTYPE` or `<!ENTITY` declarations (`URDFParseError`).
   - Python's standard `xml.etree.ElementTree` parser does not resolve external network or filesystem entities.
2. **XSS-Safe Single-File 3D Studio Rendering**:
   - All embedded URDF model JSON inside standalone HTML exports and local 3D Studio responses escapes `<` as `\u003c` and HTML-escapes document titles, preventing `<script>` breakout from untrusted link or joint names.
   - Zero external CDNs, fonts, or third-party scripts are loaded; the 3D Studio operates 100% offline.
3. **Loopback-Only Local Studio Binding**:
   - `urdf-xray studio` binds exclusively to `127.0.0.1` by default rather than `0.0.0.0`.
4. **Bounded `stdio` MCP Transport**:
   - `urdf-xray mcp` enforces a strict message size bound (`MAX_MCP_MESSAGE_BYTES`) across both NDJSON and `Content-Length` JSON-RPC 2.0 frames.

## Reporting a Vulnerability

Please report security vulnerabilities privately via [GitHub Security Advisories](https://github.com/chuanfeng-he/urdf-xray/security/advisories/new). Do not open public issues for undisclosed security findings. We aim to acknowledge reports within 48 hours and ship a fix within 7 days.
