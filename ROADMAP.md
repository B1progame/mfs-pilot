# Roadmap

## Now: make one full flight work end to end
- [ ] Taxi, takeoff, cruise, approach, landing and shutdown verified in the real game
- [ ] Career grade S
- [ ] Radio (ATC window) verified in the real game
- [ ] Stable sim rate above 4x
- [ ] Terrain awareness for mountain routes

## Next
- [ ] One installer `.exe` that needs no Python on the PC
- [ ] More aircraft verified

## Later, only when everything above works: control from your phone
- A web page (GitHub Pages) that everybody can open.
- The desktop app shows a pairing key; you paste it into the page and see and control your own flight.
- Security first: end-to-end encrypted, key can be revoked, optional login, nothing is reachable
  without the key, and no server ever stores flight data in clear text.
- GitHub Pages only serves static files, so this needs a small relay (or WebRTC with a signalling
  service). To be decided when we get there.
