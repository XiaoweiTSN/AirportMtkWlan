#pragma once

#include <HAL/Awdl/AWDLVisitPlan.hpp>

namespace MwxOffchannel {

enum class Phase : uint8_t { Home, Entering, Away, Leaving };

struct Channel {
    uint8_t primary, width, center;
};

struct Latency {
    uint32_t minimum, last, maximum;
    void record(uint64_t us) {
        last = uint32_t(us);
        if (!minimum || last < minimum) minimum = last;
        if (last > maximum) maximum = last;
    }
};

struct Visit {
    uint8_t channel;
    uint64_t end;
    uint16_t dwellMs, homeMs;
    bool active;
    bool aligned = false;
    uint8_t widthMhz = 20;
};

struct State {
    Phase phase;
    bool enabled, syncEnabled, twoGHz, openUnicast, normalSwitch, paused, cancelled, dwellTuned, homeTuned;
    uint8_t urgentChannel, lastAwayChannel;
    uint64_t urgentUntil, lastAwayData, visitEnd, awaySince, latestReturn, visitEntryLeadUS;
    uint32_t managementVisit, awayMgmtInFlight;
    bool activeVisit, alignedVisit, discoveryBoost, lastSweepBoosted;
    MtkAwdl::VisitPeerWindow peer;
    uint32_t sweepVisits, peerVisits;
    uint16_t visitDwellMs;
    // Leave time for the five-millisecond TX drain and a same-band radio move.
    static constexpr uint64_t returnMarginUS = 5000 + MtkAwdl::visitLeadUS;
    static constexpr uint64_t maxVisitUS = 400000;
    static constexpr uint64_t homeBusyGraceUS = 3000000;
    uint16_t dwellMs, homeMs;
    uint8_t slots[16], home, away;
    uint8_t awayWidth, awayCenter;
    MtkAwdl::SessionMode sessionMode;
    uint8_t dataChannel, dataWidthMhz;
    bool allowHomeData;
    uint16_t minHomeGapMs;
    bool suppressHomeBusyBlock;
    uint64_t homeSince, lastHomeData, homeBusyUntil, retryAfter;
    uint32_t enters, returns, fails, pmFail, lastErr, rx, tx;
    uint32_t actionRx, localDataRx, dataAck, dataFailed;
    Latency enterTime, returnTime;

    uint8_t awayWidthMhz() const {
        if (phase != Phase::Away) return 20;
        if (awayWidth == 2) return 80;
        if (awayWidth == 1) return 40;
        return 20;
    }

    static uint16_t clamp(int value, int low, int high) {
        return uint16_t(value < low ? low : value > high ? high : value);
    }
    uint8_t physical() const {
        return phase == Phase::Home ? home : phase == Phase::Away ? away : 0;
    }
    bool foreignReceiver(uint8_t channel, const uint8_t *frame, size_t length, const uint8_t *local) const {
        return phase != Phase::Home && away && channel == away && length >= 10 &&
            !(frame[4] & 1) && memcmp(frame + 4, local, 6) != 0;
    }
    uint64_t txUntil() const {
        return phase == Phase::Away && !cancelled && visitEnd > MtkAwdl::visitTxMarginUS ?
            visitEnd - MtkAwdl::visitTxMarginUS : 0;
    }
    void clearManagement() {
        // A late TX_FREE from an earlier visit must not debit the current visit.
        if (++managementVisit == 0) ++managementVisit;
        awayMgmtInFlight = 0;
    }
    bool accepts(uint8_t ch) const {
        return ch != home && MtkAwdl::visitSocialChannel(ch, twoGHz);
    }
    uint8_t windowChannel() const {
        return phase == Phase::Entering ? away : phase == Phase::Leaving ? home : physical();
    }
    void noteAwayData(uint8_t ch, uint64_t now) {
        lastAwayChannel = ch;
        lastAwayData = now;
        if (phase == Phase::Away && ch == away && !cancelled) {
            const auto request = plan(now);
            if (request.channel == ch && request.active && request.end > visitEnd)
                applyPlan(request);
        }
    }
    bool peerAligned(uint64_t now) const {
        return accepts(peer.channel) && peer.mask && now < peer.validUntilUS;
    }
    uint64_t entryLead(uint8_t target) const {
        return MtkAwdl::visitEntryLead(enterTime.last, home, target);
    }
    Visit plan(uint64_t now) const {
        if (peerAligned(now)) {
            const bool stayActive = phase == Phase::Away && away == peer.channel && peer.sparse() &&
                lastAwayData && now >= lastAwayData && now - lastAwayData < 200000;
            const uint64_t lead = entryLead(peer.channel);
            auto run = peer.nextRun(now, phase == Phase::Away ? 0 : lead);
            // If we arrived on the away channel slightly ahead of the scheduled slot start
            // (because of entry lead), wait in place for it instead of cancelling the visit
            // even if enterTime.last just shrank below the lead used to enter.
            const uint64_t arrivalLead = visitEntryLeadUS > lead ? visitEntryLeadUS : lead;
            if (phase == Phase::Away && away == peer.channel &&
                run.endUS && run.enterUS > now && run.enterUS - now <= arrivalLead)
                run.enterUS = now;
            if (stayActive) {
                const auto extended = peer.extendRun(now);
                if (extended.endUS && (!run.endUS || run.enterUS > now || extended.endUS > run.endUS))
                    run = extended;
            }
            if (!run.endUS || run.enterUS > now) return {};
            const uint16_t gap = minHomeGapMs ? minHomeGapMs :
                (sessionMode == MtkAwdl::SessionMode::OffChannelSession ? 60 : 100);
            const uint8_t widthMhz = (peer.channel >= 36 && peer.widthMhz >= 40) ? peer.widthMhz : 20;
            return {peer.channel, run.endUS, dwellTuned ? dwellMs : uint16_t(maxVisitUS / 1000),
                    clamp(homeTuned ? homeMs : gap, gap, 2000), true, true, widthMhz};
        }

        // Weight discovery by the host plan. Give a less frequent social channel
        // one turn in four without tying any visit to a local EAW boundary.
        const uint8_t social[] = {149, 44, 6};
        unsigned weight[3] = {};
        for (auto ch : slots) {
            for (unsigned i = 0; i < 3; ++i)
                if (ch == social[i] && accepts(ch)) ++weight[i];
        }
        unsigned primary = 0;
        for (unsigned i = 1; i < 3; ++i)
            if (weight[i] > weight[primary]) primary = i;
        if (!weight[primary]) return {};
        uint8_t target = social[primary];
        if ((sweepVisits & 3) == 3) {
            uint8_t others[2];
            unsigned count = 0;
            for (unsigned i = 0; i < 3; ++i)
                if (i != primary && weight[i]) others[count++] = social[i];
            if (count) target = others[(sweepVisits / 4) % count];
        }
        const bool urgent = accepts(urgentChannel) && now < urgentUntil;
        const bool data = accepts(lastAwayChannel) && lastAwayData && now - lastAwayData < 2000000;
        if (urgent) target = urgentChannel;
        else if (data) target = lastAwayChannel;
        else if (phase != Phase::Home && memchr(slots, away, sizeof(slots)) && accepts(away))
            target = away;

        const bool boost = discoveryBoost || urgent || data;
        // Including two 9 ms moves, the boosted cadence covers the 3+2-slot
        // discovery sequence in two visits while leaving about 60% for home.
        const uint16_t dwell = boost && !dwellTuned ? 270 : dwellMs;
        const uint16_t gap = boost && !homeTuned ? (lastSweepBoosted && !urgent && !data ? 420 : 100) : homeMs;
        return {target, UINT64_MAX, dwell, gap, boost, false};
    }
    // Pure Single-Track Strategy B data-plane gates: mutually exclusive by SessionMode.
    // HomeOnly / HomeSession / Discovery serve WCID 14 + BA only on home;
    // OffChannelSession serves WCID 14 + BA only on the away dataChannel.
    bool homeDataAllowed(uint8_t channel, uint8_t homeTxChannel) const {
        return phase == Phase::Home && homeTxChannel && channel == homeTxChannel &&
            sessionMode != MtkAwdl::SessionMode::OffChannelSession;
    }
    bool awayDataAllowed(uint8_t channel) const {
        return phase == Phase::Away && !cancelled && away && channel == away &&
            sessionMode == MtkAwdl::SessionMode::OffChannelSession;
    }
    void noteHomeActivity(uint64_t now, bool data = true) {
        if (data) lastHomeData = now;
        const uint64_t until = now + homeBusyGraceUS;
        if (until > homeBusyUntil) homeBusyUntil = until;
    }
    bool due(uint64_t now, Visit &visit) const {
        if (phase != Phase::Home || !enabled || !syncEnabled || paused || !home || now < retryAfter ||
            sessionMode == MtkAwdl::SessionMode::HomeOnly ||
            sessionMode == MtkAwdl::SessionMode::HomeSession)
            return false;
        const bool suppressBusy = suppressHomeBusyBlock ||
            sessionMode == MtkAwdl::SessionMode::OffChannelSession;
        if (!suppressBusy &&
            ((lastHomeData && now - lastHomeData < 500000) ||
             (homeBusyUntil && now < homeBusyUntil)))
            return false;
        visit = plan(now);
        return visit.channel && now - homeSince >= uint64_t(visit.homeMs) * 1000 &&
            visit.end >= now + (visit.aligned ? 30000 : 20000);
    }

    void applyPlan(Visit request) {
        activeVisit = request.active;
        alignedVisit = request.aligned;
        visitDwellMs = request.dwellMs;
        visitEnd = request.end < latestReturn ? request.end : latestReturn;
        if (phase == Phase::Away) {
            const auto dwellEnd = awaySince + uint64_t(request.dwellMs) * 1000;
            if (dwellEnd < visitEnd) visitEnd = dwellEnd;
        }
    }

    // The caller holds the workloop gate on the state-queue worker. Each wait releases it.
    template<class Radio>
    void visit(Radio &radio, Channel base, Visit request, Channel visitOverride = {}) {
        const auto target = request.channel;
        const Channel visitChannel = visitOverride.primary ? visitOverride : Channel{target, 0, target};
        visitEntryLeadUS = entryLead(target);
        latestReturn = radio.now() + maxVisitUS - returnMarginUS;
        applyPlan(request);
        cancelled = false;
        clearManagement();
        away = target;
        awayWidth = visitChannel.width;
        awayCenter = visitChannel.center;
        phase = Phase::Entering;
        radio.changed();
        uint64_t retryUS = 25000;
        bool pmSent = false;
        bool moved = false;
        int error = radio.drain();
        if (!error && !cancelled) {
            error = radio.pm1(pmSent);
            if (error) ++pmFail;
        }
        if (!error && !cancelled && radio.now() < visitEnd) {
            moved = true;
            const uint32_t filter = radio.filter();
            const bool crossBand = (base.primary <= 14) != (target <= 14);
            uint64_t start = radio.now();
            retryUS = 500000;
            error = radio.move(visitChannel, crossBand);
            const bool willDwell = !error && !cancelled && radio.now() < visitEnd;
            radio.restore(filter, target, willDwell);
            enterTime.record(radio.now() - start);
            if (!error) ++enters;
            if (willDwell && radio.now() < visitEnd) {
                phase = Phase::Away;
                lastSweepBoosted = activeVisit && !alignedVisit;
                if (alignedVisit) ++peerVisits;
                else ++sweepVisits;
                awaySince = radio.now();
                const uint64_t dwellEnd = awaySince + uint64_t(visitDwellMs) * 1000;
                if (dwellEnd < visitEnd) visitEnd = dwellEnd;
                radio.changed();
                while (!cancelled && radio.now() < visitEnd) {
                    radio.servicePeer();
                    if (cancelled || radio.now() >= visitEnd) break;
                    radio.sleepUntil(visitEnd);
                }
                radio.waitPeerIdle();
            }
            // A timed-out switch may still complete in firmware. Restore home even then.
            phase = Phase::Leaving;
            radio.closeVisitRx();
            radio.changed();
            (void)radio.drain();
            start = radio.now();
            for (unsigned attempt = 0; attempt < 2; ++attempt) {
                int back = radio.move(base, crossBand);
                radio.restore(filter, base.primary);
                if (!back) { ++returns; break; }
                ++fails;
                lastErr = uint32_t(back);
                paused = true;
            }
            returnTime.record(radio.now() - start);
        }
        const auto finished = radio.now();
        if (moved) homeSince = finished;
        if (error) {
            ++fails;
            if (!paused) lastErr = uint32_t(error);
            retryAfter = finished + retryUS;
        }
        phase = Phase::Home;
        away = 0;
        awayWidth = 0;
        awayCenter = 0;
        if (pmSent) radio.pm0();
        radio.resume();
        radio.changed();
    }
};
} // namespace MwxOffchannel
