/// \file
/// Decoder entry point, message dispatch and the Rice coding primitives.

#include "ssrz/parser.hpp"

namespace ssrz {

Result Decoder::decode(const std::vector<uint8_t> &payload) {
  Result res;
  try {
    // Peek at the header first, so the message number is reported even if the
    // body cannot be decoded.
    BitReader head(payload.data(), payload.size());
    if (head.u(12) != 4090 || head.u(4) != 7)
      throw DecodeError{"not an SSRZ message"};
    res.number = static_cast<int>(head.prefix(2, 1, 5)) + 1;
    if (!head.ok())
      throw DecodeError{"message too short"};

    // The parser may modify decoder state while it runs. Work on a copy and
    // keep it only if the whole message was consistent.
    Decoder next = *this;
    Parser p(next, payload.data(), payload.size());
    res.message = p.parse(res.number);
    p.finish();
    *this = std::move(next);
    res.status = Result::OK;
  } catch (const DecodeError &e) {
    res.error = e.what;
    res.message = std::monostate{};
  } catch (const Pending &e) {
    res.status = Result::PENDING;
    res.error = e.what;
    res.message = std::monostate{};
  }
  return res;
}

Message Parser::parse(int number) {
  u(16);       // RTCM message type 4090 and sub type 7, checked by the caller
  pc(2, 1, 5); // SSRZ message type, passed in as `number`

  // Metadata messages carry a "metadata tag" selecting the layout of the rest.
  // Only the layouts seen in real services are implemented.
  switch (number) {
  case 1:
    return highRate();
  case 2:
    return lowRate();
  case 3:
    return gridIono();
  case 4:
    return gridTropo();
  case 5:
    return regIono();
  case 6:
    return vtec();
  case 7:
    return regTropo();
  case 9:
    return timeTag();
  case 10:
    return streamId();
  case 11:
    require(pc(8) == 1, "unsupported ZM011 tag");
    satGroups();
    return GroupsUpdate{};
  case 12:
    metadataMessage();
    return MetadataUpdate{};
  case 13:
    require(pc(8) == 3, "unsupported ZM013 tag");
    return gridDefinition();
  case 24:
    require(pc(8) == 1, "unsupported ZM024 tag");
    return leapSecond();
  }
  throw DecodeError{"unsupported message type"};
}

void Parser::finish() {
  require(r_.left() < 8, "unread data at end of message");
  require(u(static_cast<unsigned>(r_.left())) == 0, "non-zero padding");
}

std::vector<bool> Parser::bitList(size_t n) {
  require(n <= r_.left(), "message too short");
  std::vector<bool> bits(n);
  for (size_t i = 0; i < n; ++i)
    bits[i] = flag();
  return bits;
}

double Parser::rice(int p, bool quotientFirst) {
  // quotient << p must stay within 64 bits for any sensible quotient
  require(p >= 0 && p <= 40, "bad bin size");
  bool negative = false;
  if (!quotientFirst)
    negative = flag();
  uint64_t q = static_cast<uint64_t>(pc(1));
  if (quotientFirst)
    negative = flag();
  uint64_t v = q << p | u(p);
  if (negative && v == 0)
    return std::numeric_limits<double>::quiet_NaN();
  return negative ? -static_cast<double>(v) : static_cast<double>(v);
}

void Parser::riceBlock(int p0, double resolution, size_t n, double *out) {
  int a = pc(2, 0, 0, 30);
  int b = pc(2, 0, 0, 40);
  for (size_t i = 0; i < n; ++i)
    out[i] = rice(p0 + b) * std::ldexp(resolution, a);
}

} // namespace ssrz
