# RTL bring-up status

These first RTL drops establish independent interfaces and deliberately expose
current implementation limits:

- `codestream_parser.sv`: recognizes SOC and length-coded marker segments through
  SOD, streams segment bytes, then forwards tile-part bytes until input `s_last`.
  It is not yet a full marker-semantic validator and does not detect EOC inside
  entropy-coded tile data.
- `tier2_packet_parser.sv`: accepts only empty packet headers (zero packet-present
  bit and zero padding). Non-empty packets are rejected; tag trees and code-block
  contribution parsing are not implemented.
- `mq_tier1_decoder.sv`: fail-closed integration boundary. It reports unsupported
  on `start`; it does not perform MQ arithmetic decoding or Tier-1 coding passes.

These are staged foundations, **not an end-to-end JPEG 2000 decoder**. Next work
is to add focused self-checking testbenches: marker framing/truncation for the
codestream scanner, empty/non-empty packet cases for Tier-2, and then replace the
MQ boundary with a table-driven decoder validated against known decision/context
vectors before enabling non-empty code-blocks.
