"""Verify unified AWDL session state machine across 5G, 2.4G, DFS, standalone, and multi-peer scenarios."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
test = r"""
#include <cassert>
#include <cstring>
#include <initializer_list>
#include <HAL/Awdl/AWDLPeerSchedule.hpp>
#include <HAL/Awdl/AWDLSessionState.hpp>
#include <HAL/Awdl/AWDLVisitPlan.hpp>
#include <HAL/MtkAwdlBa.hpp>

using namespace MtkAwdl;

struct Obs {
    uint8_t address[6]{};
    uint32_t channel = 0;
    uint32_t frames = 0;
    uint64_t lastFrameUS = 0;
    uint64_t lastScheduleUS = 0;
    uint64_t lastDataRxUS = 0;
    ItlAWDL::PeerSyncInfo sync{};
};

static const uint8_t iphone[6] = {0x22, 0x20, 0xff, 0xcd, 0xe0, 0xfa};
static const uint8_t ipad[6] = {0x3e, 0xb3, 0xc9, 0x3c, 0x8f, 0x0b};
static const uint8_t localMac[6] = {0x5e, 0xee, 0xfd, 0x5d, 0x87, 0x5f};

int main() {
    constexpr uint64_t now = 50000000;

    // 1. Mac on 5 GHz social channel (149 or 44) -> HomeOnly, zero off-channel visits.
    {
        MacRadioProfile r{};
        r.homeChannel = 149; r.homeWidthMhz = 80; r.homeAllowed = true; r.offchanEnabled = true;
        assert(r.is5G() && r.homeIs5GSocial());
        const auto pol = evaluateSessionPolicy(r, false, true, 44, true);
        assert(pol.mode == SessionMode::HomeOnly && !pol.allowOffchanVisits && pol.activeChannel == 149);
    }

    // 2. Mac on 5 GHz non-social (157) + same-channel iPhone heard FIRST on 149 with 157 in TLV 18.
    {
        MacRadioProfile r{};
        r.homeChannel = 157; r.homeWidthMhz = 80; r.homeAllowed = true; r.offchanEnabled = true;
        Obs peers[4]{};
        memcpy(peers[0].address, iphone, 6);
        peers[0].channel = 149; peers[0].frames = 1;
        peers[0].lastFrameUS = peers[0].lastScheduleUS = now;
        peers[0].sync.channels[0] = 157; peers[0].sync.opClasses[0] = 128;
        peers[0].sync.channels[2] = 149; peers[0].sync.opClasses[2] = 124;
        peers[0].sync.channels[8] = 6;   peers[0].sync.opClasses[8] = 81;
        peers[0].sync.channels[10] = 149; peers[0].sync.opClasses[10] = 124;

        const auto cls = classifyPeer(peers, iphone, r, now);
        assert(cls.locality == PeerLocality::SameChannel && cls.preferredChannel == 157);
        const auto disc = evaluateSessionPolicy(r, false, false, 0, false);
        assert(disc.mode == SessionMode::Discovery && disc.awayTlv18 == AwayTlv18Mode::MinimalSocialWithHome);
        assert(!disc.allowAwayForPeer(cls.locality));
        const auto home = evaluateSessionPolicy(r, true, true, 149, true);
        assert(home.mode == SessionMode::HomeSession && !home.allowOffchanVisits && home.activeChannel == 157);

        // Sequence probe summary formatting.
        char summary[64];
        formatPeerSequenceSummary(peers[0].sync.channels, peers[0].sync.opClasses, summary, sizeof(summary));
        assert(!strcmp(summary, "157/80x1,149/20x2,6/20x1"));
    }

    // 3. Mac on 5 GHz non-social (157) + off-channel iPhone (Wi-Fi off or ch 36).
    {
        MacRadioProfile r{};
        r.homeChannel = 157; r.homeWidthMhz = 80; r.homeAllowed = true; r.offchanEnabled = true;
        Obs peers[4]{};
        memcpy(peers[0].address, iphone, 6);
        peers[0].channel = 149; peers[0].frames = 5;
        peers[0].lastFrameUS = peers[0].lastScheduleUS = now;
        peers[0].sync.channels[0] = 36;
        peers[0].sync.channels[2] = 149;
        peers[0].sync.channels[10] = 149;

        const auto cls = classifyPeer(peers, iphone, r, now);
        assert(cls.locality == PeerLocality::OffChannel5G && cls.preferredChannel == 149);
        const auto idle = evaluateSessionPolicy(r, false, false, 0, true);
        assert(idle.mode == SessionMode::Discovery && idle.awayTlv18 == AwayTlv18Mode::MatchPeerWithHome);
        assert(idle.allowAwayForPeer(cls.locality));
        const auto active = evaluateSessionPolicy(r, false, true, 149, true);
        assert(active.mode == SessionMode::OffChannelSession && active.awayTlv18 == AwayTlv18Mode::FullAway);
        assert(active.allowOffchanVisits && active.activeChannel == 149);
    }

    // 4. Mac on 5 GHz DFS channel (52, homeAllowed=false) -> even a peer advertising 52 routes to 149.
    {
        MacRadioProfile r{};
        r.homeChannel = 52; r.homeWidthMhz = 80; r.homeAllowed = false; r.offchanEnabled = true;
        assert(r.homeRestricted());
        Obs peers[4]{};
        memcpy(peers[0].address, iphone, 6);
        peers[0].channel = 149; peers[0].frames = 5;
        peers[0].lastFrameUS = peers[0].lastScheduleUS = now;
        peers[0].sync.channels[0] = 52;
        peers[0].sync.channels[2] = 149;

        const auto cls = classifyPeer(peers, iphone, r, now);
        assert(cls.locality == PeerLocality::OffChannel5G && cls.preferredChannel == 149);
        const auto pol = evaluateSessionPolicy(r, true, true, 149, true);
        assert(pol.mode == SessionMode::OffChannelSession && pol.allowOffchanVisits && pol.activeChannel == 149);
    }

    // 5. Mac on 2.4 GHz (ch 1 or ch 6) + same-channel 2.4G iPhone vs 5G/disconnected iPhone.
    {
        MacRadioProfile r{};
        r.homeChannel = 1; r.homeWidthMhz = 20; r.homeAllowed = true; r.offchanEnabled = true;
        assert(r.is2G());
        Obs peers[4]{};
        // Same-channel 2.4G iPhone advertises ch 1 in TLV 18.
        memcpy(peers[0].address, iphone, 6);
        peers[0].channel = 149; peers[0].frames = 2;
        peers[0].lastFrameUS = peers[0].lastScheduleUS = now;
        peers[0].sync.channels[0] = 1; peers[0].sync.channels[2] = 149;
        assert(classifyPeer(peers, iphone, r, now).locality == PeerLocality::SameChannel);

        // Off-channel iPad on 5G (no ch 1 in TLV 18) -> OffChannel5G (cross-band to 149).
        memcpy(peers[1].address, ipad, 6);
        peers[1].channel = 149; peers[1].frames = 2;
        peers[1].lastFrameUS = peers[1].lastScheduleUS = now;
        peers[1].sync.channels[0] = 149; peers[1].sync.channels[2] = 149;
        const auto ipadCls = classifyPeer(peers, ipad, r, now);
        assert(ipadCls.locality == PeerLocality::OffChannel5G && ipadCls.preferredChannel == 149);
    }

    // 6. Standalone Mac (no Wi-Fi associated, homeChannel=0) -> HomeOnly (no off-channel visits).
    {
        MacRadioProfile r{};
        r.homeChannel = 0; r.offchanEnabled = true;
        assert(r.isStandalone());
        const auto pol = evaluateSessionPolicy(r, false, false, 0, false);
        assert(pol.mode == SessionMode::HomeOnly && !pol.allowOffchanVisits);
    }

    // 7. Multi-peer coexistence & mid-session Wi-Fi toggle (SameChannel -> OffChannel5G -> SameChannel).
    {
        MacRadioProfile r{};
        r.homeChannel = 157; r.homeWidthMhz = 40; r.homeAllowed = true; r.offchanEnabled = true;
        Obs peers[4]{};
        // Idle iPad on 149 only.
        memcpy(peers[0].address, ipad, 6);
        peers[0].channel = 149; peers[0].frames = 10;
        peers[0].lastFrameUS = peers[0].lastScheduleUS = now;
        peers[0].sync.channels[2] = 149;
        // iPhone heard on 157 and 149.
        memcpy(peers[1].address, iphone, 6);
        peers[1].channel = 157; peers[1].frames = 20;
        peers[1].lastFrameUS = peers[1].lastScheduleUS = now - 500000;
        peers[1].sync.channels[0] = 157;
        memcpy(peers[2].address, iphone, 6);
        peers[2].channel = 149; peers[2].frames = 5;
        peers[2].lastFrameUS = peers[2].lastScheduleUS = now - 400000;
        peers[2].sync.channels[0] = 157; peers[2].sync.channels[2] = 149;

        assert(classifyPeer(peers, ipad, r, now).locality == PeerLocality::OffChannel5G);
        assert(classifyPeer(peers, iphone, r, now).locality == PeerLocality::SameChannel);

        // Real iPhone 17 Share-Sheet burst (149/80x5, 6/20x1) while still heard on 157 < 5s ago
        // MUST keep SameChannel instead of flapping into AWAY 149!
        peers[2].lastFrameUS = peers[2].lastScheduleUS = now;
        peers[2].sync.channels[0] = 149;
        assert(classifyPeer(peers, iphone, r, now).locality == PeerLocality::SameChannel);

        // Once home 157 has been silent for >= sessionHomeStickyUS (5 s) (user actually turned off Wi-Fi),
        // the peer cleanly transitions to OffChannel5G.
        const uint64_t afterWifiOff = now + sessionHomeStickyUS;
        peers[2].lastFrameUS = peers[2].lastScheduleUS = afterWifiOff;
        assert(classifyPeer(peers, iphone, r, afterWifiOff).locality == PeerLocality::OffChannel5G);

        // User turns Wi-Fi back ON -> newer schedule restores 157 -> immediately transitions back to SameChannel.
        peers[2].lastFrameUS = peers[2].lastScheduleUS = afterWifiOff + 100000;
        peers[2].sync.channels[0] = 157;
        assert(classifyPeer(peers, iphone, r, afterWifiOff + 100000).locality == PeerLocality::SameChannel);
    }

    // 8. Recipient DELBA builder check (initiator bit = 0, TID encoded in bits 15..12).
    {
        uint8_t delba[baDelbaLength];
        buildRecipientDelba(delba, localMac, iphone, 0);
        uint16_t reason = 0;
        assert(isPeerBaAction(delba, sizeof(delba), iphone, localMac));
        assert(parseRecipientDelba(delba, sizeof(delba), reason) && reason == 37);
        uint8_t tid = 99;
        assert(!parseOriginatorDelba(delba, sizeof(delba), tid));
        buildRecipientDelba(delba, localMac, iphone, 3, true);
        assert(!memcmp(delba + 16, iphone, 6));
        assert((ItlAWDL::read16(delba + 26) >> 12) == 3 && !(ItlAWDL::read16(delba + 26) & delbaInitiator));
    }

    // 9. Dominant-social following on non-social 5 GHz (157/80):
    //    idle (157/80x6, 149/80x2) -> Share-Sheet burst (149/80x5, 6/20x1) -> Data Mode (149/80x11, 157/80x4, 6/20x1) -> idle.
    {
        MacRadioProfile r{};
        r.homeChannel = 157; r.homeWidthMhz = 80; r.homeAllowed = true; r.offchanEnabled = true;
        Obs peers[4]{};
        memcpy(peers[0].address, iphone, 6);
        peers[0].channel = 157; peers[0].frames = 20;
        peers[0].lastFrameUS = peers[0].lastScheduleUS = now;
        peers[0].sync.awPeriodTU = 16; peers[0].sync.downCounterTU = 64;
        // Idle schedule: 157/80x6, 149/80x2 -> SameChannel.
        for (int s : {0, 1, 2, 8, 9, 10}) { peers[0].sync.channels[s] = 157; peers[0].sync.opClasses[s] = 128; }
        for (int s : {3, 11}) { peers[0].sync.channels[s] = 149; peers[0].sync.opClasses[s] = 128; }
        auto cls = classifyPeer(peers, iphone, r, now);
        assert(cls.isSameChannel() && !cls.dominantSocial && cls.preferredChannel == 157);
        assert(!activeVisitPeer(peers, 157, false, {}, {}, now, true).mask);

        // Share-Sheet burst (5 slots on 149, 1 slot on 6) heard on 149 while 157 was just heard -> stays SameChannel!
        memcpy(peers[1].address, iphone, 6);
        peers[1].channel = 149; peers[1].frames = 4;
        peers[1].lastFrameUS = peers[1].lastScheduleUS = now + 100000;
        peers[1].sync.awPeriodTU = 16; peers[1].sync.downCounterTU = 64;
        for (int s : {0, 1, 2, 9, 10}) { peers[1].sync.channels[s] = 149; peers[1].sync.opClasses[s] = 128; }
        peers[1].sync.channels[8] = 6; peers[1].sync.opClasses[8] = 81;
        cls = classifyPeer(peers, iphone, r, now + 100000);
        assert(cls.isSameChannel() && !cls.dominantSocial);

        // AirDrop Data Mode (149/80x11, 157/80x4, 6/20x1) heard on 157 -> immediately promotes to OffChannel5G 149/80!
        const uint64_t tData = now + 200000;
        peers[0].lastFrameUS = peers[0].lastScheduleUS = tData;
        peers[0].lastDataRxUS = tData; // Even with recent home RX, dominant social takes priority!
        memset(peers[0].sync.channels, 0, sizeof(peers[0].sync.channels));
        memset(peers[0].sync.opClasses, 0, sizeof(peers[0].sync.opClasses));
        for (int s : {0, 1, 2, 3, 4, 5, 9, 10, 11, 12, 13}) {
            peers[0].sync.channels[s] = 149; peers[0].sync.opClasses[s] = 128;
        }
        for (int s : {6, 7, 14, 15}) {
            peers[0].sync.channels[s] = 157; peers[0].sync.opClasses[s] = 128;
        }
        peers[0].sync.channels[8] = 6; peers[0].sync.opClasses[8] = 81;
        cls = classifyPeer(peers, iphone, r, tData);
        assert(cls.locality == PeerLocality::OffChannel5G && cls.dominantSocial);
        assert(cls.preferredChannel == 149 && cls.preferredWidthMhz == 80);
        assert(peerTxChannel(peers, iphone, 157, 157, false, tData, true) == 149);
        const auto win = activeVisitPeer(peers, 157, false, {}, {}, tData, true);
        assert(win.channel == 149 && win.widthMhz == 80 && win.slotCount() == 11);
        const auto pol = evaluateSessionPolicy(r, false, true, win.channel, true, win.widthMhz);
        assert(pol.mode == SessionMode::OffChannelSession && pol.activeChannel == 149 && pol.activeWidthMhz == 80);

        // On a 149/80 router, even a peer advertising 44/80x11 stays HomeOnly.
        MacRadioProfile r149{};
        r149.homeChannel = 149; r149.homeWidthMhz = 80; r149.homeAllowed = true; r149.offchanEnabled = true;
        assert(evaluateSessionPolicy(r149, false, true, 44, true, 80).mode == SessionMode::HomeOnly);

        // Return to idle schedule (157/80x6, 149/80x2) -> immediately drops back to SameChannel!
        const uint64_t tIdle = tData + 100000;
        peers[0].lastFrameUS = peers[0].lastScheduleUS = tIdle;
        memset(peers[0].sync.channels, 0, sizeof(peers[0].sync.channels));
        memset(peers[0].sync.opClasses, 0, sizeof(peers[0].sync.opClasses));
        for (int s : {0, 1, 2, 8, 9, 10}) { peers[0].sync.channels[s] = 157; peers[0].sync.opClasses[s] = 128; }
        for (int s : {3, 11}) { peers[0].sync.channels[s] = 149; peers[0].sync.opClasses[s] = 128; }
        cls = classifyPeer(peers, iphone, r, tIdle);
        assert(cls.isSameChannel() && !cls.dominantSocial && cls.preferredChannel == 157);
    }

    // 10. 2.4 GHz home (ch 6) + peer entering Data Mode (149/80x11, 6/20x4) -> cross-band OffChannel5G 149/80!
    {
        MacRadioProfile r2g{};
        r2g.homeChannel = 6; r2g.homeWidthMhz = 20; r2g.homeAllowed = true; r2g.offchanEnabled = true;
        Obs peers[2]{};
        memcpy(peers[0].address, iphone, 6);
        peers[0].channel = 6; peers[0].frames = 10;
        peers[0].lastFrameUS = peers[0].lastScheduleUS = peers[0].lastDataRxUS = now;
        peers[0].sync.awPeriodTU = 16; peers[0].sync.downCounterTU = 64;
        for (int s : {0, 1, 2, 3, 4, 5, 9, 10, 11, 12, 13}) {
            peers[0].sync.channels[s] = 149; peers[0].sync.opClasses[s] = 128;
        }
        for (int s : {6, 7, 14, 15}) {
            peers[0].sync.channels[s] = 6; peers[0].sync.opClasses[s] = 81;
        }
        const auto cls = classifyPeer(peers, iphone, r2g, now);
        assert(cls.locality == PeerLocality::OffChannel5G && cls.dominantSocial);
        assert(cls.preferredChannel == 149 && cls.preferredWidthMhz == 80);
        const auto win = activeVisitPeer(peers, 6, false, {}, {}, now, true);
        assert(win.channel == 149 && win.widthMhz == 80 && win.slotCount() == 11);
    }

    // 11. Complete Pure Single-Track Strategy B SessionPlan + evaluateTxGate matrix across T1..T5.
    {
        uint8_t peer149And157[16]{};
        for (int s : {0, 1, 2, 3, 4, 5, 9, 10, 11, 12, 13}) peer149And157[s] = 149;
        for (int s : {6, 7, 14, 15}) peer149And157[s] = 157;
        peer149And157[8] = 6;

        // T2 (157/80) + OffChannelSession(149/80): ALWAYS allowHomeData=false, TLV 18 = 149/80 on 0..5,9..13 + 0/0 on gaps!
        MacRadioProfile r157{};
        r157.homeChannel = 157; r157.homeWidthMhz = 80; r157.homeAllowed = true; r157.offchanEnabled = true;
        const auto planB = buildSessionPlan(r157, false, true, 149, true, 80, peer149And157);
        assert(planB.policy.mode == SessionMode::OffChannelSession);
        assert(planB.dataChannel == 149 && planB.dataWidthMhz == 80 && !planB.allowHomeData);
        assert(planB.tlv18.valid && planB.minHomeGapMs == 60 && planB.suppressHomeBusyBlock);
        for (unsigned i = 0; i < 16; ++i) {
            const bool is149 = peer149And157[i] == 149;
            assert(planB.tlv18.channels[i] == (is149 ? 149 : 0));
            assert(planB.tlv18.widthsMhz[i] == (is149 ? 80 : 0));
        }
        // Strategy B TX gate on home=157: ALWAYS HoldForChannel(149) even if peerOnHomeNow=true OR holdWindowOpen=false!
        const auto holdB = evaluateTxGate(planB, true, false, 157, 157, 149, true, true);
        assert(holdB.action == TxGateAction::HoldForChannel && holdB.targetChannel == 149);
        const auto holdBExpired = evaluateTxGate(planB, true, false, 157, 157, 149, false, false);
        assert(holdBExpired.action == TxGateAction::HoldForChannel && holdBExpired.targetChannel == 149);
        assert(evaluateTxGate(planB, true, true, 149, 157, 149, false, true).action == TxGateAction::SendNow);
        // HomeSession on 157/80: allowHomeData=true, visits=0, TX sends immediately on 157.
        const auto planHome = buildSessionPlan(r157, true, false, 0, false, 20, nullptr);
        assert(planHome.policy.mode == SessionMode::HomeSession && planHome.allowHomeData && !planHome.allowAwayVisits);
        assert(evaluateTxGate(planHome, true, false, 157, 157, 157, false, true).action == TxGateAction::SendNow);

        // T2 (157/80) + pure Wi-Fi-Off peer (149/80 + 0 extension slots, no other channels): FullAway 149/80x16.
        uint8_t peerWifiOff[16]{};
        for (int s : {0, 1, 2, 3, 4}) peerWifiOff[s] = 149;
        const auto planWifiOff = buildSessionPlan(r157, false, true, 149, true, 80, peerWifiOff);
        assert(!planWifiOff.allowHomeData && planWifiOff.tlv18.valid && planWifiOff.tlv18.channels[6] == 149);

        // T3 (DFS 52/80, homeAllowed=false): allowHomeData=false, FullAway 149/80x16.
        MacRadioProfile rDfs{};
        rDfs.homeChannel = 52; rDfs.homeWidthMhz = 80; rDfs.homeAllowed = false; rDfs.offchanEnabled = true;
        uint8_t peerDfs[16]{};
        for (int s : {0, 1, 2, 3, 4, 5, 9, 10, 11, 12, 13}) peerDfs[s] = 149;
        const auto planDfs = buildSessionPlan(rDfs, false, true, 149, true, 80, peerDfs);
        assert(!planDfs.allowHomeData && planDfs.tlv18.valid && planDfs.tlv18.channels[6] == 149);

        // T4 (2.4 GHz ch 6/20 -> 149/80 cross-band): allowHomeData=false, gaps=0/0.
        MacRadioProfile r2g{};
        r2g.homeChannel = 6; r2g.homeWidthMhz = 20; r2g.homeAllowed = true; r2g.offchanEnabled = true;
        uint8_t peer2g[16]{};
        for (int s : {0, 1, 2, 3, 4, 5, 9, 10, 11, 12, 13}) peer2g[s] = 149;
        for (int s : {6, 7, 14, 15}) peer2g[s] = 6;
        const auto plan2g = buildSessionPlan(r2g, false, true, 149, true, 80, peer2g);
        assert(!plan2g.allowHomeData && plan2g.tlv18.valid && plan2g.tlv18.channels[0] == 149 &&
               plan2g.tlv18.channels[6] == 0);

        // T1 (149/80 social home) & T5 (standalone 149/80): HomeOnly, 0 visits, allowHomeData=true.
        MacRadioProfile r149{};
        r149.homeChannel = 149; r149.homeWidthMhz = 80; r149.homeAllowed = true; r149.offchanEnabled = true;
        const auto plan149 = buildSessionPlan(r149, false, true, 44, true, 80, peer149And157);
        assert(plan149.policy.mode == SessionMode::HomeOnly && !plan149.allowAwayVisits && plan149.allowHomeData);

        // 12. Multi-peer isolation: activeVisitPeer carries the selected peer's own 16-slot channels
        //     so a newer idle home peer (iPad 157x6,149x2) never contaminates an active off-channel iPhone (149x15+6x1).
        Obs multi[2]{};
        memcpy(multi[0].address, iphone, 6);
        multi[0].channel = 149; multi[0].frames = 30;
        multi[0].lastFrameUS = multi[0].lastScheduleUS = multi[0].lastDataRxUS = now;
        multi[0].sync.awPeriodTU = 16; multi[0].sync.downCounterTU = 64;
        for (int s = 0; s < 16; ++s) {
            multi[0].sync.channels[s] = (s == 8) ? 6 : 149;
            multi[0].sync.opClasses[s] = (s == 8) ? 81 : 128;
        }
        memcpy(multi[1].address, ipad, 6);
        multi[1].channel = 157; multi[1].frames = 10;
        multi[1].lastFrameUS = multi[1].lastScheduleUS = now + 10000; // Fresher than iPhone!
        multi[1].sync.awPeriodTU = 16; multi[1].sync.downCounterTU = 64;
        for (int s : {0, 1, 2, 8, 9, 10}) { multi[1].sync.channels[s] = 157; multi[1].sync.opClasses[s] = 128; }
        for (int s : {3, 11}) { multi[1].sync.channels[s] = 149; multi[1].sync.opClasses[s] = 128; }

        const auto selectedWin = activeVisitPeer(multi, 157, false, {}, {}, now + 10000, true);
        assert(selectedWin.channel == 149 && selectedWin.slotCount() == 15);
        assert(selectedWin.channels[0] == 149 && selectedWin.channels[6] == 149 && selectedWin.channels[8] == 6);
        const auto isolatedPlan = buildSessionPlan(r157, false, true, selectedWin.channel, true,
                                                   selectedWin.widthMhz, selectedWin.channels);
        assert(!isolatedPlan.allowHomeData && isolatedPlan.tlv18.channels[6] == 149 && isolatedPlan.tlv18.channels[8] == 0);

        // 13. Bystander dominant-social peer (149/80x11, ZERO traffic with this Mac) must NEVER
        //     trigger activeVisitPeer / hijack the radio.
        Obs bystander[2]{};
        memcpy(bystander[0].address, iphone, 6);
        bystander[0].channel = 157; bystander[0].frames = 40;
        bystander[0].lastFrameUS = bystander[0].lastScheduleUS = now;
        bystander[0].lastDataRxUS = 0; // Zero traffic with us!
        bystander[0].sync.awPeriodTU = 16; bystander[0].sync.downCounterTU = 64;
        for (int s : {0, 1, 2, 3, 4, 5, 9, 10, 11, 12, 13}) {
            bystander[0].sync.channels[s] = 149; bystander[0].sync.opClasses[s] = 128;
        }
        for (int s : {6, 7, 14, 15}) {
            bystander[0].sync.channels[s] = 157; bystander[0].sync.opClasses[s] = 128;
        }
        bystander[0].sync.channels[8] = 6; bystander[0].sync.opClasses[8] = 81;
        assert(!activeVisitPeer(bystander, 157, false, {}, {}, now, true).mask);
        // Once this Mac actually exchanges data with it (even on 157), it promotes immediately.
        bystander[0].lastDataRxUS = now;
        assert(activeVisitPeer(bystander, 157, false, {}, {}, now, true).channel == 149);
    }
}
"""
with tempfile.TemporaryDirectory(prefix="mtk-awdl-session-") as directory:
    source = Path(directory) / "test.cpp"
    binary = Path(directory) / "test"
    source.write_text(test)
    subprocess.run(["clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-I", str(root / "include"),
                    str(source), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
