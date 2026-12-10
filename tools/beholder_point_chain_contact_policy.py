"""Pure decision rules for contact on the prototype point-chain leg.

This does not detect contacts, transfer load, build a withdrawal path, or
dispatch motion. The caller must supply fresh observations for the same pose.
"""

from enum import Enum, auto


class ContactEvidence(Enum):
    NONE = auto()
    HEAD_ONLY = auto()
    EXTERNAL_SECTION = auto()
    PREDICTED_BLOCK = auto()
    UNKNOWN = auto()


class ConfirmedContact(Enum):
    OWN_ASSEMBLY = auto()
    EXTERNAL_HEAD = auto()
    EXTERNAL_SECTION = auto()


def summarize_contact_evidence(contacts, *, complete, predicted_block):
    """Summarize one already classified contact snapshot for the current pose.

    `complete` means fresh, complete, and unambiguous for this leg. A caller
    with missing or unclassified observations must pass False. Predictive
    sweep results are separate: never put them in `contacts` as real contacts.
    """
    if type(complete) is not bool or type(predicted_block) is not bool:
        raise ValueError("Explicit contact completeness and predictive block flags required")
    if not isinstance(contacts, (tuple, list)) or any(type(c) is not ConfirmedContact for c in contacts):
        raise ValueError("Expected a list or tuple of confirmed contact classifications")
    if not complete:
        return ContactEvidence.UNKNOWN
    if ConfirmedContact.EXTERNAL_SECTION in contacts:
        return ContactEvidence.EXTERNAL_SECTION
    if predicted_block:
        return ContactEvidence.PREDICTED_BLOCK
    if ConfirmedContact.EXTERNAL_HEAD in contacts:
        return ContactEvidence.HEAD_ONLY
    return ContactEvidence.NONE


class SupportState(Enum):
    FREE = auto()
    LOAD_BEARING = auto()
    UNKNOWN = auto()


class WithdrawalClearance(Enum):
    CLEAR = auto()
    BLOCKED = auto()
    UNKNOWN = auto()


class ContactDecision(Enum):
    NO_RECOIL_REQUEST = auto()
    HOLD = auto()
    REQUEST_LOAD_TRANSFER = auto()
    OFFER_GUARDED_WITHDRAWAL = auto()


def decide_contact_response(contact, support, withdrawal, *, recoil_enabled):
    """Classify one observation; an offer is not authorization to apply motion.

    HEAD_ONLY means no concurrent external section contact. Predicted overlap
    stops the current attempt but never asserts section contact. After load
    transfer the caller must read support and clearance again; a transfer
    request alone never changes LOAD_BEARING to FREE.
    """
    if (type(contact) is not ContactEvidence or type(support) is not SupportState
            or type(withdrawal) is not WithdrawalClearance or type(recoil_enabled) is not bool):
        raise ValueError("Explicit contact, support, clearance and recoil-mode observations required")
    if contact in (ContactEvidence.NONE, ContactEvidence.HEAD_ONLY):
        return ContactDecision.NO_RECOIL_REQUEST
    if (contact is not ContactEvidence.EXTERNAL_SECTION or not recoil_enabled
            or support is SupportState.UNKNOWN or withdrawal is not WithdrawalClearance.CLEAR):
        return ContactDecision.HOLD
    if support is SupportState.LOAD_BEARING:
        return ContactDecision.REQUEST_LOAD_TRANSFER
    return ContactDecision.OFFER_GUARDED_WITHDRAWAL
