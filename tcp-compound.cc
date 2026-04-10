#include "tcp-compound.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include <cmath>

namespace ns3 {

NS_LOG_COMPONENT_DEFINE ("TcpCompound");
NS_OBJECT_ENSURE_REGISTERED (TcpCompound);

TypeId
TcpCompound::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::TcpCompound")
    .SetParent<TcpCongestionOps> ()
    .SetGroupName ("Internet")
    .AddConstructor<TcpCompound> ();
  return tid;
}

TcpCompound::TcpCompound ()
  : m_dwnd (0),
    m_baseRtt (0),
    m_srtt (0),
    m_alpha (0.125),    // 1/8
    m_beta (0.5),       // 1/2
    m_zeta (0.5),
    m_gamma (30.0),
    m_lowWnd (41),
    m_k (0.75),       // 3/4
    m_ackedSegments (0),
    m_cwndAtRttStart (0)
{
}

TcpCompound::TcpCompound (const TcpCompound& sock)
  : TcpCongestionOps (sock),
    m_dwnd (sock.m_dwnd),
    m_baseRtt (sock.m_baseRtt),
    m_srtt (sock.m_srtt),
    m_alpha (sock.m_alpha),
    m_beta (sock.m_beta),
    m_zeta (sock.m_zeta),
    m_gamma (sock.m_gamma),
    m_lowWnd (sock.m_lowWnd),
    m_k (sock.m_k),
    m_ackedSegments (sock.m_ackedSegments),
    m_cwndAtRttStart (sock.m_cwndAtRttStart)
{
}

TcpCompound::~TcpCompound ()
{
}

Ptr<TcpCongestionOps>
TcpCompound::Fork ()
{
  return CopyObject<TcpCompound> (this);
}

std::string
TcpCompound::GetName () const
{
  return "TcpCompound";
}

void
TcpCompound::PktsAcked (Ptr<TcpSocketState> tcb,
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
    m_srtt = r;
  else
    m_srtt = 0.875 * m_srtt + 0.125 * r;

  m_ackedSegments += segmentsAcked;
}

void
TcpCompound::UpdateDwnd (Ptr<TcpSocketState> tcb)
{
  if (m_baseRtt == 0.0 || m_srtt == 0.0)
    return;

  // Only enable delay-based congestion control when the window is large enough
  uint32_t cwnd_segments = tcb->m_cWnd.Get () / tcb->m_segmentSize;
  if (cwnd_segments < m_lowWnd)
    {
      m_dwnd = 0.0;
      return;
    }

  double W = tcb->m_cWnd.Get () + m_dwnd;

  double expected = W / m_baseRtt;
  double actual   = W / m_srtt;

  double diff = (expected - actual) * m_baseRtt;

  if (diff < m_gamma)   // network underutilized, increase dwnd aggressively
    {
      double inc = m_alpha * pow (W, m_k);
      m_dwnd += inc * tcb->m_segmentSize;
    }
  else   // early congestion(queue builds), reduce smoothly
    {
      double dec = m_zeta * (diff - m_gamma);
      m_dwnd -= dec;
      if (m_dwnd < 0)
        m_dwnd = 0;
    }
}

void
TcpCompound::IncreaseWindow (Ptr<TcpSocketState> tcb,
                             uint32_t segmentsAcked)
{
  if (tcb->m_cWnd < tcb->m_ssThresh)
    {
      // Slow start: normal Reno
      tcb->m_cWnd += tcb->m_segmentSize;
      return;
    }

  UpdateDwnd (tcb);

  double W = tcb->m_cWnd.Get () + m_dwnd;
  double inc = (double) tcb->m_segmentSize / W;

  tcb->m_cWnd += inc * tcb->m_segmentSize;
}

uint32_t
TcpCompound::GetSsThresh (Ptr<const TcpSocketState> tcb,
                          uint32_t bytesInFlight)
{
  m_dwnd = std::max ((1.0 - m_beta) * (tcb->m_cWnd.Get () + m_dwnd)
                      - (tcb->m_cWnd.Get () / 2), 0.0);

  return std::max (2 * tcb->m_segmentSize,
                   bytesInFlight / 2);
}

void
TcpCompound::CongestionStateSet (Ptr<TcpSocketState> tcb, TcpSocketState::TcpCongState_t newState)
{
  if (newState == TcpSocketState::CA_LOSS)
    {
      m_dwnd = 0.0;   // On timeout(RTO), reset delay-based window(dwnd) and disable delay component
      m_ackedSegments = 0;
    }

}

} // namespace ns3
