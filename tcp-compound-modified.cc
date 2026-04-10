#include "tcp-compound-modified.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include <algorithm>
#include <cmath>

namespace ns3 {

NS_LOG_COMPONENT_DEFINE ("TcpCompoundModified");
NS_OBJECT_ENSURE_REGISTERED (TcpCompoundModified);

TypeId
TcpCompoundModified::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::TcpCompoundModified")
    .SetParent<TcpCongestionOps> ()
    .SetGroupName ("Internet")
    .AddConstructor<TcpCompoundModified> ();
  return tid;
}

TcpCompoundModified::TcpCompoundModified ()
  : m_dwnd (0),
    m_baseRtt (0),
    m_srtt (0),
    m_rttVar (0),
    m_lastQueue (0),
    m_queueTrend (0),
    m_alpha (0.125),    // 1/8
    m_beta (0.5),       // 1/2
    m_zeta (0.5),
    m_gamma (30.0),
    m_k (0.75),       // 3/4
    m_alphaCurrent (0.125),
    m_betaCurrent (0.5),
    m_zetaCurrent (0.5),
    m_bwError (0),
    m_lowWnd (41),
    m_ackedSegments (0),
    m_cwndAtRttStart (0),
    m_bandwidthEstimate (DataRate ("0bps")),
    m_maxBandwidth (DataRate ("0bps")),
    m_rateOps (nullptr)
{
}

TcpCompoundModified::TcpCompoundModified (const TcpCompoundModified& sock)
  : TcpCongestionOps (sock),
    m_dwnd (sock.m_dwnd),
    m_baseRtt (sock.m_baseRtt),
    m_srtt (sock.m_srtt),
    m_rttVar (sock.m_rttVar),
    m_lastQueue (sock.m_lastQueue),
    m_queueTrend (sock.m_queueTrend),
    m_alpha (sock.m_alpha),
    m_beta (sock.m_beta),
    m_zeta (sock.m_zeta),
    m_gamma (sock.m_gamma),
    m_k (sock.m_k),
    m_alphaCurrent (sock.m_alphaCurrent),
    m_betaCurrent (sock.m_betaCurrent),
    m_zetaCurrent (sock.m_zetaCurrent),
    m_bwError (sock.m_bwError),
    m_lowWnd (sock.m_lowWnd),
    m_ackedSegments (sock.m_ackedSegments),
    m_cwndAtRttStart (sock.m_cwndAtRttStart),
    m_bandwidthEstimate (sock.m_bandwidthEstimate),
    m_maxBandwidth (sock.m_maxBandwidth),
    m_rateOps (sock.m_rateOps)
{
}

TcpCompoundModified::~TcpCompoundModified ()
{
}

Ptr<TcpCongestionOps>
TcpCompoundModified::Fork ()
{
  return CopyObject<TcpCompoundModified> (this);
}

std::string
TcpCompoundModified::GetName () const
{
  return "TcpCompoundModified";
}

void
TcpCompoundModified::SetRateOps (Ptr<TcpRateOps> rateOps)
{
  m_rateOps = rateOps;
}

bool
TcpCompoundModified::HasCongControl () const
{
  return true;
}

double
TcpCompoundModified::Clamp (double value, double low, double high) const
{
  return std::max (low, std::min (value, high));
}

void
TcpCompoundModified::PktsAcked (Ptr<TcpSocketState> tcb,
                        uint32_t segmentsAcked,
                        const Time& rtt)
{
  if (rtt.IsZero ())
    return;

  double r = rtt.GetSeconds ();

  // Update baseRTT: minimum RTT ever observed
  if (m_baseRtt == 0.0 || r < m_baseRtt)
    m_baseRtt = r;

  // Exponentially smoothed RTT
  if (m_srtt == 0.0)
    {
      m_srtt = r;
      m_rttVar = r / 2.0;
    }
  else
    {
      const double absErr = std::fabs (m_srtt - r);
      m_rttVar = 0.75 * m_rttVar + 0.25 * absErr;
      m_srtt = 0.875 * m_srtt + 0.125 * r;
    }

  m_ackedSegments += segmentsAcked;

  const double queueEstimate =
      std::max (0.0, static_cast<double> (tcb->GetCwndInSegments ()) * (1.0 - m_baseRtt / m_srtt));
  const double queueDelta = queueEstimate - m_lastQueue;
  m_queueTrend = 0.8 * m_queueTrend + 0.2 * queueDelta;
  m_lastQueue = queueEstimate;
}

void
TcpCompoundModified::UpdateAdaptiveGains (double queueEstimate, double bandwidthError)
{
  const double rttVarRatio = (m_baseRtt > 0.0) ? m_rttVar / m_baseRtt : 0.0;
  const double queueTrendRatio =
      (queueEstimate > 1.0) ? m_queueTrend / queueEstimate : m_queueTrend;
  const double normalizedQueueGrowth = Clamp (queueTrendRatio, 0.0, 1.0);
  const double instability =
      Clamp (0.45 * rttVarRatio + 0.30 * normalizedQueueGrowth + 0.25 * bandwidthError, 0.0, 1.0);
  const double stability = 1.0 - instability;

  m_alphaCurrent = m_alpha * (0.60 + 1.20 * stability);
  m_betaCurrent = Clamp (m_beta + 0.30 * instability, 0.35, 0.90);
  m_zetaCurrent = m_zeta * (0.70 + 1.30 * instability);
}

void
TcpCompoundModified::UpdateDwnd (Ptr<TcpSocketState> tcb)
{
  if (m_baseRtt == 0.0 || m_srtt == 0.0)
    {
      return;
    }

  // Only enable delay-based congestion control when the window is large enough
  uint32_t cwnd_segments = tcb->m_cWnd.Get () / tcb->m_segmentSize;
  if (cwnd_segments < m_lowWnd)
    {
      m_dwnd = 0.0;
      return;
    }

  double W = tcb->m_cWnd.Get () + m_dwnd;
  double expected = W / m_baseRtt;
  double actual = W / m_srtt;
  double diff = (expected - actual) * m_baseRtt;
  const double queueEstimate =
      std::max (0.0, static_cast<double> (cwnd_segments) * (1.0 - m_baseRtt / m_srtt));

  UpdateAdaptiveGains (queueEstimate, m_bwError);

  if (diff < m_gamma)   // network underutilized, increase dwnd aggressively
    {
      double inc = m_alphaCurrent * std::pow (W / tcb->m_segmentSize, m_k) * tcb->m_segmentSize;
      m_dwnd += inc;
    }
  else   // early congestion(queue builds), reduce smoothly
    {
      double dec = m_zetaCurrent * (diff - m_gamma) * tcb->m_segmentSize;
      m_dwnd -= dec;
      if (m_dwnd < 0)
        {
          m_dwnd = 0;
        }
    }
}

void
TcpCompoundModified::UpdateBandwidthModel (Ptr<TcpSocketState> tcb,
                                           const TcpRateOps::TcpRateSample& rs)
{
  if (!rs.IsValid () || rs.m_deliveryRate == DataRate ("0bps"))
    {
      return;
    }

  const double sampleRate = static_cast<double> (rs.m_deliveryRate.GetBitRate ());
  const double currentRate = static_cast<double> (m_bandwidthEstimate.GetBitRate ());

  if (currentRate <= 0.0)
    {
      m_bandwidthEstimate = rs.m_deliveryRate;
    }
  else
    {
      const double estimatedRate = 0.80 * currentRate + 0.20 * sampleRate;
      m_bandwidthEstimate = DataRate (static_cast<uint64_t> (estimatedRate));
    }

  m_maxBandwidth = DataRate (std::max (m_maxBandwidth.GetBitRate (),
                                       m_bandwidthEstimate.GetBitRate ()));

  if (currentRate > 0.0)
    {
      m_bwError = Clamp (std::fabs (sampleRate - currentRate) / currentRate, 0.0, 1.0);
    }
  else
    {
      m_bwError = 0.0;
    }

  if (!tcb->m_pacing)
    {
      tcb->m_pacing = true;
    }

  const double queuePenalty = Clamp (m_lastQueue / std::max (1.0, static_cast<double> (m_lowWnd)),
                                     0.0, 0.30);
  const double pacingGain = Clamp (1.10 - 0.20 * m_bwError - queuePenalty, 0.85, 1.25);
  tcb->m_pacingRate =
      DataRate (static_cast<uint64_t> (m_bandwidthEstimate.GetBitRate () * pacingGain));
}

uint32_t
TcpCompoundModified::ComputeModelWindow (Ptr<const TcpSocketState> tcb) const
{
  const uint32_t minWindow = 2 * tcb->m_segmentSize;
  if (m_baseRtt == 0.0 || m_bandwidthEstimate.GetBitRate () == 0)
    {
      return std::max (minWindow, tcb->m_cWnd.Get ());
    }

  const double bdpBytes =
      (static_cast<double> (m_bandwidthEstimate.GetBitRate ()) / 8.0) * m_baseRtt;
  const double stabilityMargin = Clamp (0.15 - 0.10 * m_bwError, 0.05, 0.20);
  const double target = std::max<double> (minWindow, bdpBytes * (1.0 + stabilityMargin) + m_dwnd);

  return static_cast<uint32_t> (target);
}

void
TcpCompoundModified::IncreaseWindow (Ptr<TcpSocketState> tcb,
                             uint32_t segmentsAcked)
{
  if (tcb->m_cWnd < tcb->m_ssThresh)
    {
      tcb->m_cWnd += segmentsAcked * tcb->m_segmentSize;
      return;
    }

  UpdateDwnd (tcb);

  const double W = std::max (static_cast<double> (tcb->m_segmentSize),
                             static_cast<double> (tcb->m_cWnd.Get ()) + m_dwnd);
  const double inc = (static_cast<double> (segmentsAcked) * tcb->m_segmentSize) / W;
  tcb->m_cWnd += std::max (1.0, inc * tcb->m_segmentSize);
}

void
TcpCompoundModified::CongControl (Ptr<TcpSocketState> tcb,
                                  const TcpRateOps::TcpRateConnection& rc,
                                  const TcpRateOps::TcpRateSample& rs)
{
  (void) rc;

  if (tcb->m_cWnd < tcb->m_ssThresh)
    {
      tcb->m_cWnd += std::max (rs.m_ackedSacked, tcb->m_segmentSize);
      UpdateBandwidthModel (tcb, rs);
      return;
    }

  UpdateBandwidthModel (tcb, rs);
  UpdateDwnd (tcb);

  const uint32_t current = tcb->m_cWnd.Get ();
  const uint32_t target = ComputeModelWindow (tcb);
  const uint32_t ackCredit = std::max (rs.m_ackedSacked, tcb->m_segmentSize);

  if (current < target)
    {
      const uint32_t growthStep = std::max (tcb->m_segmentSize,
                                            std::min (ackCredit, target - current));
      tcb->m_cWnd = current + growthStep;
    }
  else
    {
      const double reduction = m_betaCurrent * static_cast<double> (current - target);
      const uint32_t maxReduction = (current > 2 * tcb->m_segmentSize) ?
                                        current - 2 * tcb->m_segmentSize :
                                        0;
      const uint32_t reductionStep =
          std::min (maxReduction,
                    static_cast<uint32_t> (std::max (1.0, reduction)));
      tcb->m_cWnd = std::max (2 * tcb->m_segmentSize, current - reductionStep);
    }
}

uint32_t
TcpCompoundModified::GetSsThresh (Ptr<const TcpSocketState> tcb,
                          uint32_t bytesInFlight)
{
  m_dwnd = std::max ((1.0 - m_betaCurrent) * (tcb->m_cWnd.Get () + m_dwnd)
                      - (tcb->m_cWnd.Get () / 2), 0.0);

  const uint32_t modelTarget = ComputeModelWindow (tcb);
  return std::max (2 * tcb->m_segmentSize,
                   std::min (bytesInFlight / 2, modelTarget));
}

void
TcpCompoundModified::CongestionStateSet (Ptr<TcpSocketState> tcb, TcpSocketState::TcpCongState_t newState)
{
  if (newState == TcpSocketState::CA_LOSS)
    {
      m_dwnd = 0.0;   // On timeout(RTO), reset delay-based window(dwnd) and disable delay component
      m_ackedSegments = 0;
      m_queueTrend = 0.0;
      m_lastQueue = 0.0;
      m_bwError = 0.0;
      if (m_bandwidthEstimate.GetBitRate () > 0)
        {
          m_bandwidthEstimate = DataRate (std::max<uint64_t> (1, m_bandwidthEstimate.GetBitRate () / 2));
        }
    }

  if (newState == TcpSocketState::CA_OPEN)
    {
      tcb->m_pacing = true;
    }
}

} // namespace ns3
